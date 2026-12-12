import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.lateral import apply_std_steer_angle_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.nissan import nissancan
from opendbc.car.nissan.values import CAR, CarControllerParams
from opendbc.car.common.filter_simple import FirstOrderFilter

from opendbc.sunnypilot.car.nissan import leaf_long
from opendbc.sunnypilot.car.nissan.icbm import IntelligentCruiseButtonManagementInterface

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState


class CarController(CarControllerBase, IntelligentCruiseButtonManagementInterface):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.car_fingerprint = CP.carFingerprint

    self.angle_filter = FirstOrderFilter(0.0, 0.1, DT_CTRL)

    self.apply_angle_last = 0

    self.packer = CANPacker(dbc_names[Bus.pt])

    # Emulated ADAS standstill hold: ramp the friction request up to its ceiling
    # until the car latches its own hold, then let go like the stock unit does.
    self.leaf_hold_latched = False
    self.leaf_stopping = False
    self.leaf_stop_pressure = 0.

  def _update_leaf_long(self, CC, CS) -> list:
    long_active = CC.longActive
    actuators = CC.actuators
    stopping = actuators.longControlState == LongCtrlState.stopping
    v_ego = CS.out.vEgo

    accel = float(np.clip(actuators.accel, leaf_long.ACCEL_MIN, leaf_long.ACCEL_MAX))
    drive_pressure = leaf_long.accel_to_brake_pressure(accel) if accel < leaf_long.PROPILOT_ACCEL_MIN else 0
    in_stop_phase = long_active and stopping and not self.leaf_hold_latched and v_ego < leaf_long.STOP_V_EGO

    if not long_active:
      self.leaf_hold_latched = False
      self.leaf_stopping = False
      self.leaf_stop_pressure = 0.
      t = leaf_long.PROPILOT_INACTIVE_T
      pressure = 0
      brake_mode = False
      active = False
    elif self.leaf_hold_latched:
      if not stopping:
        self.leaf_hold_latched = False
        self.leaf_stopping = False
        self.leaf_stop_pressure = 0.
      # while holding, the ADAS fully hands control to the car's own brake hold
      t = leaf_long.PROPILOT_INACTIVE_T
      pressure = 0
      brake_mode = True
      active = False
    elif in_stop_phase:
      # build the friction request up to the ceiling so the car latches its own
      # standstill hold, starting from whatever we were already asking for
      if not self.leaf_stopping:
        self.leaf_stopping = True
        self.leaf_stop_pressure = float(drive_pressure)
      self.leaf_stop_pressure = min(self.leaf_stop_pressure + leaf_long.STOP_PRESSURE_RAMP * DT_CTRL,
                                    float(leaf_long.BRAKE_PRESSURE_MAX))
      t = leaf_long.PROPILOT_BRAKE_T
      pressure = int(self.leaf_stop_pressure)
      brake_mode = True
      active = True
      if pressure >= leaf_long.BRAKE_PRESSURE_MAX and abs(v_ego) < 0.1:
        self.leaf_hold_latched = True
    else:
      self.leaf_stopping = False
      self.leaf_stop_pressure = 0.
      if accel < leaf_long.PROPILOT_ACCEL_MIN:
        t = leaf_long.PROPILOT_BRAKE_T
        pressure = drive_pressure
        brake_mode = True
      else:
        t = leaf_long.accel_to_t(accel)
        pressure = 0
        brake_mode = False
      active = True

    state = leaf_long.adas_state_byte(CS.cruise_throttle_msg)
    can_sends = [
      leaf_long.create_accel_command(t, self.frame, active, state),
      leaf_long.create_brake_command(pressure, self.frame, active and pressure > 0, brake_mode),
    ]

    if self.frame % leaf_long.ADAS_STATUS_DIV == 0:
      status_counters = self.frame // leaf_long.ADAS_STATUS_DIV
      can_sends.append(leaf_long.create_adas_status(self.packer, CS.out.cruiseState.enabled,
                                                    CS.out.cruiseState.available, status_counters))

    if self.frame % leaf_long.ADAS_HEARTBEAT_DIV == 0:
      can_sends.append(leaf_long.create_adas_heartbeat(self.frame // leaf_long.ADAS_HEARTBEAT_DIV))

    if self.frame % leaf_long.ADAS_CAMERA_DIV == 0:
      can_sends.extend(leaf_long.create_adas_camera_msgs(self.frame // leaf_long.ADAS_CAMERA_DIV))

    # the rest of the ADAS' own transmissions, at their stock rates
    if self.frame % leaf_long.V_CAN_100HZ_DIV == 0:
      can_sends.append(leaf_long.create_adas_108(self.frame // leaf_long.V_CAN_100HZ_DIV))
    if self.frame % leaf_long.V_CAN_50HZ_DIV == 0:
      half = self.frame // leaf_long.V_CAN_50HZ_DIV
      can_sends.append(leaf_long.create_adas_27a(half, CS.out.vEgo, CS.out.brakePressed))
      can_sends.append(leaf_long.create_adas_3d0(half))
    if self.frame % leaf_long.V_CAN_10HZ_DIV == 0:
      tenth = self.frame // leaf_long.V_CAN_10HZ_DIV
      can_sends.append(leaf_long.create_adas_4cb())
      can_sends.append(leaf_long.create_adas_4ed(tenth))
      can_sends.append(leaf_long.create_adas_53e())

    if self.frame % leaf_long.CRUISE_STATE_DIV == 0:
      counters = self.frame // leaf_long.CRUISE_STATE_DIV
      can_sends.append(leaf_long.create_cruise_state(self.packer, CS.out.cruiseState.enabled, self.leaf_hold_latched, counters))

    if self.frame % leaf_long.HUD_DIV == 0:
      available = CS.out.cruiseState.available
      speed_mph = bool(CS.hud_settings_msg.get("SPEED_MPH", 0))
      set_speed_kph = CS.out.cruiseState.speed * 3.6
      can_sends.append(leaf_long.create_hud(self.packer, CS.out.cruiseState.enabled, available, CC.latActive,
                                            set_speed_kph, CC.hudControl, speed_mph))

    if self.frame % leaf_long.HUD_INFO_DIV == 0:
      steer_hud_alert = CC.hudControl.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw)
      can_sends.append(leaf_long.create_hud_info(self.packer, steer_hud_alert))

    # 0x180 and 0x239 are forwarded by the ADAS from V-CAN onto the chassis bus,
    # so keep forwarding them live; freeze them and the chassis control module
    # loses the car state it arbitrates with.
    if self.frame % leaf_long.PROPULSION_FEEDBACK_DIV == 0 and CS.propulsion_feedback_msg:
      can_sends.append(leaf_long.create_propulsion_feedback_msg(self.packer, CS.propulsion_feedback_msg))

    if self.frame % leaf_long.CRUISE_THROTTLE_DIV == 0:
      counter = self.frame // leaf_long.CRUISE_THROTTLE_DIV
      can_sends.append(leaf_long.create_cruise_throttle_msg(self.packer, CS.cruise_throttle_msg, counter))

    if self.frame % int(leaf_long.ADAS_TESTER_PRESENT_INTERVAL_S / DT_CTRL) == 0:
      can_sends.append(leaf_long.create_tester_present())

    return can_sends

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel

    can_sends = []

    emulated_adas = self.CP.openpilotLongitudinalControl and leaf_long.adas_disabled is True
    if self.CP.openpilotLongitudinalControl:
      # The controller is the only place that knows openpilot gave up while the
      # emulated cruise was still on; hand it back so CarState can cancel it.
      CS.leaf_long_force_cancel = pcm_cancel_cmd

    ### STEER ###
    steer_hud_alert = 1 if hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw) else 0

    # At low speeds and at high steering angles, EPS is sensitive to jitter in angle request. Smooth to fix uncomfortable response.
    if CC.latActive:
      self.angle_filter.update_alpha(float(np.interp(CS.out.vEgo, [5, 10, 20], [0.2, 0.1, 0.0])))
      self.angle_filter.update(actuators.steeringAngleDeg)
    else:
      self.angle_filter.x = actuators.steeringAngleDeg

    # windup slower
    self.apply_angle_last = apply_std_steer_angle_limits(self.angle_filter.x, self.apply_angle_last, CS.out.vEgoRaw,
                                                         CS.out.steeringAngleDeg, CC.latActive, CarControllerParams.ANGLE_LIMITS)

    lkas_max_torque = 0
    if CC.latActive:
      # Max torque from driver before EPS will give up and not apply torque
      if not bool(CS.out.steeringPressed):
        lkas_max_torque = CarControllerParams.LKAS_MAX_TORQUE
      else:
        # Scale max torque based on how much torque the driver is applying to the wheel.
        # Start scaling torque at STEER_THRESHOLD down to 0.2. If we don't scale this low, EPS will temp fault from high driver and LKAS torque
        lkas_max_torque = max(
          CarControllerParams.LKAS_MIN_TORQUE,
          CarControllerParams.LKAS_MAX_TORQUE - 0.6 * max(0, abs(CS.out.steeringTorque) - CarControllerParams.STEER_THRESHOLD),
        )

    if self.CP.carFingerprint == CAR.NISSAN_ALTIMA and pcm_cancel_cmd:
      can_sends.append(nissancan.create_acc_cancel_cmd(self.packer, self.car_fingerprint, CS.cruise_throttle_msg))

    if emulated_adas:
      can_sends.extend(self._update_leaf_long(CC, CS))
    elif self.CP.carFingerprint != CAR.NISSAN_ALTIMA and self.frame % 2 == 0:
      can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame, pcm_cancel_cmd))

    can_sends.append(nissancan.create_steering_control(
      self.packer, self.apply_angle_last, self.frame, CC.latActive, lkas_max_torque))

    # Below are the HUD messages. We copy the stock message and modify
    if self.CP.carFingerprint != CAR.NISSAN_ALTIMA and not emulated_adas:
      if self.frame % 2 == 0:
        can_sends.append(nissancan.create_lkas_hud_msg(self.packer, CS.lkas_hud_msg, CC_SP.mads.enabled, hud_control.leftLaneVisible,
                                                       hud_control.rightLaneVisible, hud_control.leftLaneDepart, hud_control.rightLaneDepart))

      if self.frame % 50 == 0:
        can_sends.append(nissancan.create_lkas_hud_info_msg(
          self.packer, CS.lkas_hud_info_msg, steer_hud_alert
        ))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    if self.CP.openpilotLongitudinalControl:
      new_actuators.accel = float(np.clip(actuators.accel, leaf_long.ACCEL_MIN, leaf_long.ACCEL_MAX))

    self.frame += 1
    return new_actuators, can_sends
