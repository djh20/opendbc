import copy
import math
import time
from collections import deque
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, DT_CTRL, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.carlog import carlog
from opendbc.car.interfaces import CarStateBase
from opendbc.car.nissan.values import CAR, DBC, CarControllerParams
from opendbc.sunnypilot.car.nissan import leaf_long
from opendbc.sunnypilot.car.nissan.carstate_ext import CarStateExt

ButtonType = structs.CarState.ButtonEvent.Type

TORQUE_SAMPLES = 12


class CarState(CarStateBase, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.lkas_hud_msg = {}
    self.lkas_hud_info_msg = {}

    self.steeringTorqueSamples = deque(TORQUE_SAMPLES*[0], TORQUE_SAMPLES)
    self.shifter_values = can_define.dv["GEARBOX"]["GEAR_SHIFTER"]

    self.distance_button = 0

    # Emulated ADAS (alpha longitudinal): the stock unit is silenced and this keeps
    # the cruise state it used to provide. The controller writes back force_cancel.
    self.leaf_long = leaf_long.LeafLongState()
    self.leaf_long_force_cancel = False
    self.adas_seen_since: float | None = None
    self.adas_last_seen: float | None = None
    self.takeover_requested_since: float | None = None
    self.hud_settings_msg = {}
    self.propulsion_feedback_msg = {}

    # Low-speed speed estimate: the wheel speed sensors drop to 0 below ~1 kph, so the last
    # ~1 kph of a stop is dead-reckoned from the car's longitudinal accelerometer (0x292).
    self.leaf_accel_seen = False
    self.leaf_accel_filtered = 0.0
    self.leaf_accel_bias: float | None = None
    self.leaf_low_speed_v: float | None = None
    self.leaf_last_v_meas = 0.0
    self.leaf_last_a_ego = 0.0
    self.leaf_zero_time = 0.0
    self.leaf_standstill_time = 0.0

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_adas = can_parsers[Bus.adas]

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    prev_distance_button = self.distance_button
    self.distance_button = cp.vl["CRUISE_THROTTLE"]["FOLLOW_DISTANCE_BUTTON"]

    if self.CP.carFingerprint in (CAR.NISSAN_ROGUE, CAR.NISSAN_XTRAIL, CAR.NISSAN_ALTIMA):
      ret.gasPressed = bool(cp.vl["GAS_PEDAL"]["GAS_PEDAL"] > 3)
    elif self.CP.carFingerprint in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC):
      ret.gasPressed = bool(cp.vl["CRUISE_THROTTLE"]["GAS_PEDAL"] > 3)

    if self.CP.carFingerprint in (CAR.NISSAN_ROGUE, CAR.NISSAN_XTRAIL, CAR.NISSAN_ALTIMA):
      ret.brakePressed = bool(cp.vl["DOORS_LIGHTS"]["USER_BRAKE_PRESSED"])
    elif self.CP.carFingerprint in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC):
      ret.brakePressed = bool(cp.vl["CRUISE_THROTTLE"]["USER_BRAKE_PRESSED"])

    fl = cp.vl["WHEEL_SPEEDS_FRONT"]["WHEEL_SPEED_FL"] * CV.KPH_TO_MS
    fr = cp.vl["WHEEL_SPEEDS_FRONT"]["WHEEL_SPEED_FR"] * CV.KPH_TO_MS
    rl = cp.vl["WHEEL_SPEEDS_REAR"]["WHEEL_SPEED_RL"] * CV.KPH_TO_MS
    rr = cp.vl["WHEEL_SPEEDS_REAR"]["WHEEL_SPEED_RR"] * CV.KPH_TO_MS
    # safety uses the rear wheel speeds for the speed measurement and angle limiting
    ret.vEgoRaw = (rl + rr) / 2.0

    if self.CP.carFingerprint in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC) and self.CP.openpilotLongitudinalControl:
      ret.vEgo, ret.aEgo, ret.standstill = self._update_leaf_speed(cp, fl, fr, rl, rr)
    else:
      v_ego_raw_full = (fl + fr + rl + rr) / 4.0
      ret.vEgo, ret.aEgo = self.update_speed_kf(v_ego_raw_full)
      ret.standstill = cp.vl["WHEEL_SPEEDS_REAR"]["WHEEL_SPEED_RL"] == 0.0 and cp.vl["WHEEL_SPEEDS_REAR"]["WHEEL_SPEED_RR"] == 0.0

    if self.CP.carFingerprint == CAR.NISSAN_ALTIMA:
      ret.cruiseState.enabled = bool(cp.vl["CRUISE_STATE"]["CRUISE_ENABLED"])
    else:
      ret.cruiseState.enabled = bool(cp_adas.vl["CRUISE_STATE"]["CRUISE_ENABLED"])

    if self.CP.carFingerprint in (CAR.NISSAN_ROGUE, CAR.NISSAN_XTRAIL):
      ret.seatbeltUnlatched = cp.vl["HUD"]["SEATBELT_DRIVER_LATCHED"] == 0
      ret.cruiseState.available = bool(cp_cam.vl["PRO_PILOT"]["CRUISE_ON"])
    elif self.CP.carFingerprint in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC):
      if self.CP.carFingerprint == CAR.NISSAN_LEAF:
        ret.seatbeltUnlatched = cp.vl["SEATBELT"]["SEATBELT_DRIVER_LATCHED"] == 0
      elif self.CP.carFingerprint == CAR.NISSAN_LEAF_IC:
        ret.seatbeltUnlatched = cp.vl["CANCEL_MSG"]["CANCEL_SEATBELT"] == 1
      ret.cruiseState.available = bool(cp.vl["CRUISE_THROTTLE"]["CRUISE_AVAILABLE"])
    elif self.CP.carFingerprint == CAR.NISSAN_ALTIMA:
      ret.seatbeltUnlatched = cp.vl["HUD"]["SEATBELT_DRIVER_LATCHED"] == 0
      ret.cruiseState.available = bool(cp_adas.vl["PRO_PILOT"]["CRUISE_ON"])

    if self.CP.carFingerprint == CAR.NISSAN_ALTIMA:
      speed = cp.vl["PROPILOT_HUD"]["SET_SPEED"]
    else:
      speed = cp_adas.vl["PROPILOT_HUD"]["SET_SPEED"]

    if speed != 254:
      if self.CP.carFingerprint in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC):
        conversion = CV.MPH_TO_MS if cp.vl["HUD_SETTINGS"]["SPEED_MPH"] else CV.KPH_TO_MS
      else:
        conversion = CV.MPH_TO_MS if cp.vl["HUD"]["SPEED_MPH"] else CV.KPH_TO_MS
      ret.cruiseState.speed = speed * conversion

    # Altima EPS faults when user overrides above a certain torque.
    # It also faults on sharp curves, although the threshold is unknown at this time
    if self.CP.carFingerprint == CAR.NISSAN_ALTIMA:
      ret.steeringTorque = cp_cam.vl["STEER_TORQUE_SENSOR"]["STEER_TORQUE_DRIVER"]
      ret.steerFaultTemporary = cp_cam.vl["STEER_TORQUE_SENSOR"]["LKAS_STATUS"] == 9
      ret.steeringAngleDeg = cp_cam.vl["STEER_TORQUE_SENSOR"]["STEER_ANGLE"]
    else:
      ret.steeringTorque = cp.vl["STEER_TORQUE_SENSOR"]["STEER_TORQUE_DRIVER"]
      lkas_status = int(cp.vl["STEER_TORQUE_SENSOR"]["LKAS_STATUS"])
      ret.steerFaultTemporary = lkas_status == 9
      if self.CP.openpilotLongitudinalControl:
        # The emulated ADAS is the only one asking for LKAS, so the EPS state is the only
        # signal that it gave up: 14 = inhibited until the car restarts.
        ret.steerFaultPermanent = lkas_status == 14
      ret.steeringAngleDeg = cp.vl["STEER_TORQUE_SENSOR"]["STEER_ANGLE"]

    self.steeringTorqueSamples.append(ret.steeringTorque)
    # Filtering driver torque to prevent steeringPressed false positives
    ret.steeringPressed = bool(abs(sum(self.steeringTorqueSamples) / TORQUE_SAMPLES) > CarControllerParams.STEER_THRESHOLD)

    ret.leftBlinker = bool(cp.vl["LIGHTS"]["LEFT_BLINKER"])
    ret.rightBlinker = bool(cp.vl["LIGHTS"]["RIGHT_BLINKER"])

    ret.doorOpen = any([cp.vl["DOORS_LIGHTS"]["DOOR_OPEN_RR"],
                        cp.vl["DOORS_LIGHTS"]["DOOR_OPEN_RL"],
                        cp.vl["DOORS_LIGHTS"]["DOOR_OPEN_FR"],
                        cp.vl["DOORS_LIGHTS"]["DOOR_OPEN_FL"]])

    ret.espDisabled = bool(cp.vl["ESP"]["ESP_DISABLED"])

    can_gear = int(cp.vl["GEARBOX"]["GEAR_SHIFTER"])
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

    # stock lkas should be off
    # TODO: is this needed?
    if self.CP.carFingerprint == CAR.NISSAN_ALTIMA:
      ret.invalidLkasSetting = bool(cp.vl["LKAS_SETTINGS"]["LKAS_ENABLED"])
    else:
      ret.invalidLkasSetting = bool(cp_adas.vl["LKAS_SETTINGS"]["LKAS_ENABLED"])

    self.cruise_throttle_msg = copy.copy(cp.vl["CRUISE_THROTTLE"])

    if self.CP.carFingerprint in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC):
      self.cancel_msg = copy.copy(cp.vl["CANCEL_MSG"])

    if self.CP.carFingerprint != CAR.NISSAN_ALTIMA:
      self.lkas_hud_msg = copy.copy(cp_adas.vl["PROPILOT_HUD"])
      self.lkas_hud_info_msg = copy.copy(cp_adas.vl["PROPILOT_HUD_INFO_MSG"])

    if self.CP.openpilotLongitudinalControl:
      self.hud_settings_msg = copy.copy(cp.vl["HUD_SETTINGS"])
      self.propulsion_feedback_msg = copy.copy(cp.vl["PROPULSION_FEEDBACK"])
      # CRUISE_STATE arrives at 10 Hz, so "seen this update" flickers. Track the last
      # time a frame actually arrived and treat the unit as alive within a short window.
      if any(len(vals) for vals in cp_adas.vl_all.get("CRUISE_STATE", {}).values()):
        self.adas_last_seen = time.monotonic()
      adas_transmitting = (self.adas_last_seen is not None and
                           time.monotonic() - self.adas_last_seen <= leaf_long.ADAS_ALIVE_TIMEOUT_S)
      self._update_leaf_long(ret, adas_transmitting)

    CarStateExt.update_ext(self, ret, ret_sp, can_parsers)

    ret.buttonEvents = [
      *create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise}),
      *self.button_events,
    ]

    return ret, ret_sp

  def _update_leaf_speed(self, cp, fl: float, fr: float, rl: float, rr: float) -> tuple[float, float, bool]:
    """Speed/acceleration estimate handling the wheel-speed cutoff at ~1 kph.

    All four wheel speeds are trusted only while they are reporting; below the cutoff the
    sensors snap to 0 while the car is still rolling, and feeding that to the speed filter
    produces both a false standstill and a large deceleration spike. Dead-reckon the last
    ~1 kph with the car's longitudinal accelerometer (0x292 ACCEL.ROUGH_ACCEL) instead, and
    keep the speed filter fed with that estimate so vEgo/aEgo stay continuous through the stop.
    """
    wheel_speeds = (fl, fr, rl, rr)
    wheels_valid = all(v > 0.0 for v in wheel_speeds)
    wheel_v = sum(wheel_speeds) / 4.0

    accel_msg = cp.vl["ACCEL"]
    first_accel = not self.leaf_accel_seen
    if any(len(vals) for vals in cp.vl_all.get("ACCEL", {}).values()):
      self.leaf_accel_seen = True

    if not self.leaf_accel_seen:
      # No accelerometer on the bus: fall back to the raw wheel speeds.
      self.leaf_last_v_meas = wheel_v
      ret_v, ret_a = self.update_speed_kf(wheel_v)
      self.leaf_last_a_ego = ret_a
      return ret_v, ret_a, rl == 0.0 and rr == 0.0

    raw_accel = accel_msg["ROUGH_ACCEL"]
    if first_accel:
      self.leaf_accel_filtered = raw_accel
      self.leaf_accel_bias = raw_accel - self.leaf_last_a_ego / leaf_long.CAR_ACCEL_GAIN
    else:
      self.leaf_accel_filtered += (1.0 - math.exp(-DT_CTRL / leaf_long.CAR_ACCEL_TAU)) * (raw_accel - self.leaf_accel_filtered)
    car_accel = leaf_long.CAR_ACCEL_GAIN * (self.leaf_accel_filtered - self.leaf_accel_bias)

    if wheels_valid or self.leaf_last_v_meas > leaf_long.LOW_SPEED_DEAD_RECKON_MAX_V:
      # Wheels are trustworthy, or all zero at speed (a fault, not the low-speed cutoff).
      self.leaf_low_speed_v = None
      self.leaf_zero_time = 0.0
      v_meas = wheel_v if wheels_valid else 0.0
    else:
      self.leaf_zero_time += DT_CTRL
      if self.leaf_low_speed_v is None:
        self.leaf_low_speed_v = self.leaf_last_v_meas
      v_prev = self.leaf_low_speed_v
      if v_prev > 0.0 or car_accel > leaf_long.LOW_SPEED_LAUNCH_ACCEL:
        v_prev = max(0.0, v_prev + car_accel * DT_CTRL)
      if v_prev <= leaf_long.STANDSTILL_V and car_accel <= leaf_long.LOW_SPEED_LAUNCH_ACCEL:
        v_prev = 0.0
      if self.leaf_zero_time >= leaf_long.LOW_SPEED_ZERO_TIMEOUT_S:
        v_prev = 0.0
      self.leaf_low_speed_v = v_prev
      v_meas = v_prev

    ret_v, ret_a = self.update_speed_kf(v_meas)
    standstill = v_meas <= leaf_long.STANDSTILL_V

    self.leaf_last_v_meas = v_meas
    self.leaf_last_a_ego = ret_a

    if wheels_valid and v_meas > 0.5 and abs(ret_a) < 4.0:
      # Wheel-derived acceleration is accurate here: learn the accelerometer's offset/slope.
      target_bias = self.leaf_accel_filtered - ret_a / leaf_long.CAR_ACCEL_GAIN
      alpha = 1.0 - math.exp(-DT_CTRL / leaf_long.CAR_ACCEL_BIAS_TAU)
      self.leaf_accel_bias += alpha * (target_bias - self.leaf_accel_bias)
      self.leaf_standstill_time = 0.0
    elif standstill:
      self.leaf_standstill_time += DT_CTRL
      if self.leaf_standstill_time > 0.5:
        alpha = 1.0 - math.exp(-DT_CTRL / leaf_long.CAR_ACCEL_BIAS_TAU)
        self.leaf_accel_bias += alpha * (self.leaf_accel_filtered - self.leaf_accel_bias)
    else:
      self.leaf_standstill_time = 0.0

    return ret_v, ret_a, standstill

  def _update_leaf_long(self, ret: structs.CarState, adas_transmitting: bool) -> None:
    now = time.monotonic()

    if leaf_long.adas_disabled is False:
      # Could not silence the ADAS: it is still driving, so refuse to engage.
      ret.accFaulted = True
      return

    if leaf_long.adas_disabled is None:
      # Takeover in progress: the controller emulates the ADAS' V-CAN traffic and
      # requests the programming session. Do not engage longitudinal until the unit
      # is confirmed silent; keep the cruise state openpilot sees as not engaged.
      ret.cruiseState.enabled = False
      ret.cruiseState.speed = 0.
      ret.cruiseState.speedCluster = 0.
      ret.invalidLkasSetting = False
      if not leaf_long.takeover_started:
        # The controller has not started silencing the ADAS yet.
        self.adas_seen_since = None
        self.takeover_requested_since = None
        return
      if adas_transmitting:
        self.adas_seen_since = None
        if self.takeover_requested_since is None:
          self.takeover_requested_since = now
        elif now - self.takeover_requested_since > leaf_long.TAKEOVER_TIMEOUT_S:
          carlog.error("Nissan Leaf: ADAS did not go silent, not enabling longitudinal")
          leaf_long.set_adas_disabled(False)
          ret.accFaulted = True
        return
      # The ADAS has stopped transmitting: silence from now on means the takeover
      # worked, but a single quiet update is not enough (segment boundaries exist).
      if self.adas_seen_since is None:
        self.adas_seen_since = now
      elif now - self.adas_seen_since > leaf_long.ADAS_RESUME_CONFIRM_S:
        carlog.warning("Nissan Leaf: ADAS silenced, enabling alpha longitudinal")
        leaf_long.set_adas_disabled(True)
      return

    if adas_transmitting:
      if self.adas_seen_since is None:
        self.adas_seen_since = now
      elif now - self.adas_seen_since > leaf_long.ADAS_RESUME_CONFIRM_S:
        # The programming session dropped and the unit is driving again. Hand control
        # back: emulating on top of it would put two ECUs on the same id.
        carlog.error("Nissan Leaf: ADAS unit is transmitting again, giving longitudinal back to it")
        leaf_long.set_adas_disabled(False)
        ret.accFaulted = True
        return
    else:
      self.adas_seen_since = None

    # The ADAS unit is silenced, so the cruise state and set speed it used to send
    # are produced here from the wheel buttons instead.
    self.leaf_long.update(self.cruise_throttle_msg, ret.vEgo, ret.brakePressed, self.leaf_long_force_cancel)

    ret.cruiseState.enabled = self.leaf_long.enabled
    ret.cruiseState.available = self.leaf_long.available
    if self.leaf_long.enabled:
      ret.cruiseState.speed = self.leaf_long.v_cruise_kph * CV.KPH_TO_MS
      ret.cruiseState.speedCluster = ret.cruiseState.speed
    else:
      ret.cruiseState.speed = 0.
      ret.cruiseState.speedCluster = 0.
    ret.invalidLkasSetting = False

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    pt_messages = []
    if CP.carFingerprint in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC) and CP.openpilotLongitudinalControl:
      # 0x292 ACCEL is used for the low-speed speed estimate below the wheel-speed cutoff;
      # ignore_alive so its absence on another trim does not fault the bus.
      pt_messages.append(("ACCEL", float("nan")))
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, 1 if CP.carFingerprint == CAR.NISSAN_ALTIMA else 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0 if CP.carFingerprint == CAR.NISSAN_ALTIMA else 1),
      Bus.adas: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
