import time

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
    self.leaf_gas_prev = False
    self.leaf_cruise_enabled_sent = False
    self.leaf_long_aux = 0
    # Leaving a standstill runs a short resume handshake on CRUISE_STATE before the car
    # is allowed to act on a propulsion/brake request again (see leaf_long.CRUISE_RESUME).
    self.leaf_resuming = False
    self.leaf_resume_ticks = 0
    self.leaf_resume_announced = False
    # Friction-brake pressure handed to the car's own hold after latching, released gradually.
    self.leaf_hold_pressure = 0.
    # Low-speed closed-loop trim added to the open-loop friction pressure model.
    self.leaf_brake_trim = 0.
    # Last friction pressure commanded, so entering the standstill build does not drop it.
    self.leaf_last_pressure = 0.
    # Time spent at the pressure ceiling before declaring a standstill.
    self.leaf_stop_dwell = 0.

    # When the ADAS takeover (silencing) was started; None until the first onroad cycle.
    self.leaf_takeover_start: float | None = None

  def _update_leaf_long(self, CC, CS) -> list:
    can_sends = []
    now = time.monotonic()
    if self.leaf_takeover_start is None:
      self.leaf_takeover_start = now

    emulating = leaf_long.adas_disabled is True
    takeover = leaf_long.adas_disabled is None

    # Work out this frame's long request up front: the standstill/resume state on CRUISE_STATE
    # below and the chassis request later both have to reflect the same decision.
    plan = self._leaf_long_plan(CC, CS)

    # The car latches an ACC-inhibit flag on its V-CAN if the ADAS' messages go quiet
    # for ~0.25 s, and only then stops acting on 0x2B0/0x1C3. Emulate the ADAS' own
    # V-CAN traffic from the very first onroad cycle: the harness relay opens shortly
    # after ControlsReady, after which the car only sees what we put on bus 0 (the real
    # ADAS is isolated on bus 2), and the takeover below must never leave a gap.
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
      enabled = emulating and CS.out.cruiseState.enabled
      # The panda enters and exits longitudinal controls on the CRUISE_ENABLED bit of the
      # CRUISE_STATE we send (nissan_tx_hook), so this is what it currently believes.
      self.leaf_cruise_enabled_sent = enabled
      standstill = False
      resume = False
      if enabled:
        if self.leaf_hold_latched:
          standstill = True
        elif self.leaf_resuming:
          # Stock hands the standstill hold back with 0x1c (standstill + resume) and then
          # 0x0c (resume) before returning to 0x08; the CCM faults on a direct 0x18 -> 0x08.
          resume = True
          if self.leaf_resume_ticks == 0:
            standstill = True
            self.leaf_resume_announced = True
          self.leaf_resume_ticks += 1
          if self.leaf_resume_ticks >= leaf_long.CRUISE_RESUME_FRAMES:
            self.leaf_resuming = False
      can_sends.append(leaf_long.create_cruise_state(self.packer, enabled, standstill, resume, counters))

    if self.frame % leaf_long.HUD_DIV == 0:
      available = CS.out.cruiseState.available
      speed_mph = bool(CS.hud_settings_msg.get("SPEED_MPH", 0))
      set_speed_kph = CS.out.cruiseState.speed * 3.6
      can_sends.append(leaf_long.create_hud(self.packer, emulating and CS.out.cruiseState.enabled, available, CC.latActive,
                                            set_speed_kph, CC.hudControl, speed_mph))

    if self.frame % leaf_long.HUD_INFO_DIV == 0:
      steer_hud_alert = CC.hudControl.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw)
      can_sends.append(leaf_long.create_hud_info(self.packer, steer_hud_alert))

    warmed = now - self.leaf_takeover_start >= leaf_long.TAKEOVER_WARMUP_S

    # Chassis frames must never stop: the VCM watches the ADAS on Chassis CAN 2 and
    # latches an ACC inhibit (0x239 b4 bit7) ~0.25 s after those frames go quiet. So
    # start emitting them the instant we silence the ADAS (neutral, since openpilot is
    # not engaged yet) rather than waiting for the silence confirmation - the brief
    # overlap with the shutting-down ADAS is tolerated by the panda's 2 s relay window
    # and the frames carry the same idle request.
    if emulating or (takeover and warmed):
      can_sends.extend(self._leaf_long_chassis(plan, CS))

    if takeover and warmed:
      # Only silence the ADAS once the harness relay has switched to car safety mode,
      # so its silence is on the isolated ADAS-side bus. Retry until CarState confirms
      # it went quiet.
      leaf_long.set_takeover_started()
      if self.frame % int(leaf_long.ADAS_SESSION_RETRY_INTERVAL_S / DT_CTRL) == 0:
        can_sends.append(leaf_long.create_session_request())

    if self.frame % int(leaf_long.ADAS_TESTER_PRESENT_INTERVAL_S / DT_CTRL) == 0:
      can_sends.append(leaf_long.create_tester_present())

    return can_sends

  def _leaf_long_plan(self, CC, CS) -> tuple[int, int, bool, bool]:
    """Decide this frame's 0x2B0/0x1C3 request and advance the standstill state.

    Returns (t, pressure, brake_mode, active)."""
    actuators = CC.actuators
    acc_engaged = CS.out.cruiseState.enabled
    # Mirror the panda's longitudinal gate (controls_allowed && !gas_pressed_prev) so we never
    # emit a request it rejects. controls_allowed follows the CRUISE_STATE we send ourselves, so
    # it is only granted once that frame has gone out (up to one 10 Hz period late); the driver's
    # gas clears it too, but that must only neutralise the request - the ACC engaged bit itself
    # stays set through an override, exactly as the stock ADAS does.
    engage_cond = CC.longActive and acc_engaged and self.leaf_cruise_enabled_sent and not CS.out.accFaulted
    long_allowed = engage_cond and not (CS.out.gasPressed or self.leaf_gas_prev)
    self.leaf_gas_prev = CS.out.gasPressed
    stopping = actuators.longControlState == LongCtrlState.stopping
    v_ego = CS.out.vEgo

    accel = float(np.clip(actuators.accel, leaf_long.ACCEL_MIN, leaf_long.ACCEL_MAX))
    # regen cannot deliver much (or anything) at low speed, so the friction brake takes over
    regen_limit = leaf_long.regen_accel_limit(v_ego)
    drive_pressure = leaf_long.accel_to_brake_pressure(accel, v_ego) if accel < regen_limit else 0
    in_stop_phase = long_allowed and stopping and not self.leaf_hold_latched and v_ego < leaf_long.STOP_V_EGO

    if self.leaf_hold_latched and not stopping:
      # Time to leave the standstill hold. Stock only starts driving again from here after
      # the CRUISE_STATE resume handshake, so keep the request neutral until it has gone out.
      self.leaf_hold_latched = False
      self.leaf_stopping = False
      self.leaf_stop_pressure = 0.
      self.leaf_hold_pressure = 0.
      self.leaf_stop_dwell = 0.
      self.leaf_resuming = True
      self.leaf_resume_ticks = 0
      self.leaf_resume_announced = False

    t = leaf_long.PROPILOT_INACTIVE_T
    pressure = 0
    brake_mode = False
    if not long_allowed:
      self.leaf_hold_latched = False
      self.leaf_resuming = False
      self.leaf_stopping = False
      self.leaf_stop_pressure = 0.
      self.leaf_hold_pressure = 0.
      self.leaf_stop_dwell = 0.
      self.leaf_brake_trim = 0.
      # ACC is still engaged through a gas override: only the request goes neutral, the engaged
      # bit stays set (stock keeps 0x2B0 engaged and 0x28F ACC_ENGAGED = 1 through one).
      active = acc_engaged
    elif self.leaf_hold_latched:
      # Hold the car with the friction brake for the whole standstill. The car's own hold is
      # not something we can confirm (the wheel speeds read 0 while creeping below ~1 kph), so
      # keep a pressure floor applied instead of releasing to 0 like stock.
      self.leaf_hold_pressure = max(leaf_long.HOLD_PRESSURE_FLOOR,
                                    self.leaf_hold_pressure - leaf_long.HOLD_RELEASE_RAMP * DT_CTRL)
      pressure = int(self.leaf_hold_pressure)
      brake_mode = True
      active = False
    elif in_stop_phase:
      # build the friction request up to the ceiling so the car latches its own
      # standstill hold, starting from whatever we were already asking for
      self.leaf_resuming = False
      self.leaf_brake_trim = 0.
      if not self.leaf_stopping:
        self.leaf_stopping = True
        self.leaf_stop_dwell = 0.
        # continue from the pressure we were already asking for (including the low-speed
        # trim) instead of dropping to the open-loop base and ramping back up
        self.leaf_stop_pressure = float(max(drive_pressure, self.leaf_last_pressure))
      self.leaf_stop_pressure = min(self.leaf_stop_pressure + leaf_long.STOP_PRESSURE_RAMP * DT_CTRL,
                                    float(leaf_long.BRAKE_PRESSURE_MAX))
      t = leaf_long.PROPILOT_BRAKE_T
      pressure = int(self.leaf_stop_pressure)
      brake_mode = True
      active = True
      # Dwell at full pressure before handing over: vEgo is 0 for anything below ~1 kph, so
      # "v_ego < 0.1" does not prove the car has actually stopped.
      if pressure >= leaf_long.BRAKE_PRESSURE_MAX:
        self.leaf_stop_dwell += DT_CTRL
        if self.leaf_stop_dwell >= leaf_long.HOLD_DWELL_S:
          self.leaf_hold_latched = True
          self.leaf_hold_pressure = float(leaf_long.BRAKE_PRESSURE_MAX)
          self.leaf_stop_dwell = 0.
      else:
        self.leaf_stop_dwell = 0.
    else:
      self.leaf_stopping = False
      self.leaf_stop_pressure = 0.
      self.leaf_stop_dwell = 0.
      if accel < regen_limit:
        t = leaf_long.PROPILOT_BRAKE_T
        pressure = self._leaf_long_apply_trim(drive_pressure, accel, v_ego, CS.out.aEgo)
        brake_mode = True
      else:
        self.leaf_brake_trim *= 0.9
        t = leaf_long.accel_to_t(accel)
      active = True

    self.leaf_last_pressure = pressure
    return t, pressure, brake_mode, active

  def _leaf_long_apply_trim(self, base_pressure: float, accel: float, v_ego: float, a_ego: float) -> int:
    """Close the loop on the measured acceleration for the friction brake at walking pace.

    The open-loop pressure model under-delivers at low speed (the car coasts at ~4 kph) and
    over-delivers when the regen/regen-cutoff hands over at ~1 kph (a lurch into the stop).
    A bounded PI trim on (a_ego - accel) tracks the requested decel through both.
    """
    if v_ego < leaf_long.TRIM_V_MAX and a_ego > leaf_long.TRIM_A_EGO_MIN:
      error = float(np.clip(a_ego - accel, -2.0, 2.0))  # > 0: decelerating less than requested
      kp_term = float(np.clip(leaf_long.TRIM_KP * error, -leaf_long.TRIM_KP_MAX, leaf_long.TRIM_KP_MAX))
      if abs(error) < leaf_long.TRIM_I_BAND:  # do not wind up while the car is still responding
        self.leaf_brake_trim = float(np.clip(self.leaf_brake_trim + error * leaf_long.TRIM_KI * DT_CTRL,
                                             leaf_long.TRIM_MIN, leaf_long.TRIM_MAX))
      base_pressure += kp_term + self.leaf_brake_trim
    else:
      self.leaf_brake_trim *= 0.9
    return int(round(np.clip(base_pressure, 0, leaf_long.BRAKE_PRESSURE_MAX)))

  def _leaf_long_chassis(self, plan: tuple[int, int, bool, bool], CS) -> list:
    """Chassis-side long control + forwards, only once the ADAS is silenced."""
    t, pressure, brake_mode, active = plan

    # The resume frame goes out earlier this cycle, so until it has been announced the
    # request stays neutral: the car must never see motion commanded while it still
    # believes it is in standstill (that latches its fault).
    if self.leaf_resuming and not self.leaf_resume_announced:
      t = leaf_long.PROPILOT_INACTIVE_T
      pressure = 0
      brake_mode = True
      active = False

    state = leaf_long.adas_state_byte(CS.cruise_throttle_msg)
    self.leaf_long_aux = (self.leaf_long_aux + 1) & 0x3
    if t == leaf_long.PROPILOT_BRAKE_T:
      aux = leaf_long.AUX_BRAKE
    elif t == leaf_long.PROPILOT_INACTIVE_T:
      aux = leaf_long.AUX_IDLE
    else:
      aux = self.leaf_long_aux
    can_sends = [
      leaf_long.create_accel_command(t, self.frame, active, state, aux),
      # The friction brake has its own active bit: stock keeps it asserted while releasing
      # the standstill hold even though the propulsion request has already gone idle.
      leaf_long.create_brake_command(pressure, self.frame, pressure > 0, brake_mode),
    ]

    if self.frame % leaf_long.ADAS_STATUS_DIV == 0:
      status_counters = self.frame // leaf_long.ADAS_STATUS_DIV
      # ACC_ENGAGED tracks the 0x2B0 engaged bit, exactly as stock does, so the CCM never
      # sees ACC_ENGAGED=1 while the request itself says not engaged (e.g. gas override).
      can_sends.append(leaf_long.create_adas_status(self.packer, active,
                                                    CS.out.cruiseState.available, status_counters))

    if self.frame % leaf_long.ADAS_HEARTBEAT_DIV == 0:
      can_sends.append(leaf_long.create_adas_heartbeat(self.frame // leaf_long.ADAS_HEARTBEAT_DIV))

    if self.frame % leaf_long.ADAS_CAMERA_DIV == 0:
      can_sends.extend(leaf_long.create_adas_camera_msgs(self.frame // leaf_long.ADAS_CAMERA_DIV))

    # 0x180 and 0x239 are forwarded by the ADAS from V-CAN onto the chassis bus,
    # so keep forwarding them live; freeze them and the chassis control module
    # loses the car state it arbitrates with.
    if self.frame % leaf_long.PROPULSION_FEEDBACK_DIV == 0 and CS.propulsion_feedback_msg:
      can_sends.append(leaf_long.create_propulsion_feedback_msg(self.packer, CS.propulsion_feedback_msg))

    if self.frame % leaf_long.CRUISE_THROTTLE_DIV == 0:
      counter = self.frame // leaf_long.CRUISE_THROTTLE_DIV
      can_sends.append(leaf_long.create_cruise_throttle_msg(self.packer, CS.cruise_throttle_msg, counter))

    return can_sends

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel

    can_sends = []

    leaf_long_active = self.CP.openpilotLongitudinalControl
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

    if leaf_long_active:
      can_sends.extend(self._update_leaf_long(CC, CS))
    elif self.CP.carFingerprint != CAR.NISSAN_ALTIMA and self.frame % 2 == 0:
      can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame, pcm_cancel_cmd))

    can_sends.append(nissancan.create_steering_control(
      self.packer, self.apply_angle_last, self.frame, CC.latActive, lkas_max_torque))

    # Below are the HUD messages. We copy the stock message and modify
    if self.CP.carFingerprint != CAR.NISSAN_ALTIMA and not leaf_long_active:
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
