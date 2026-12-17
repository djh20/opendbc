"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.
This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Nissan Leaf longitudinal without extra hardware: put the stock ADAS unit into a
KWP programming session so it stops transmitting, then emulate it from the comma.

The ADAS unit is the node that sends the longitudinal requests on Chassis CAN 2
(0x2B0 propulsion/regen, 0x1C3 friction brake). It also forwards two live car
messages onto that bus (0x180 propulsion feedback, 0x239 cruise/pedals), sends
the cruise state on V-CAN (0x30F) and keeps the ProPILOT HUD alive (0x2B1,
0x4CC). All of that has to be produced here instead.

This is sunnypilot-only and only used when alpha longitudinal is enabled.
"""
import time

import numpy as np

from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.isotp_parallel_query import IsoTpParallelQuery
from opendbc.car.nissan.nissancan import nissan_checksum

# ADAS diagnostic access (see tools/scripts/car/custom/nissan_leaf_adas_notes.md)
ADAS_ECU_ADDR = 0x75D              # request id, response is 0x77D (+0x20)
# Opening the session happens before the panda switches to car safety mode, while
# the harness relay is still merged, so the request goes out on the car V-CAN.
ADAS_SESSION_BUS = 0
# Keeping the session alive happens with the relay intercepting: the ADAS unit is
# then isolated on the ADAS side of the harness, which is panda bus 2.
ADAS_TESTER_PRESENT_BUS = 2
ADAS_SESSION_REQUEST = b"\x10\x85"  # KWP programming session: stops normal CAN TX
ADAS_DEFAULT_REQUEST = b"\x10\x81"  # KWP default session: resumes normal CAN TX
# KWP answers with a positive response (0x50) plus the session it accepted; accept
# any positive response, the exact session byte is not consistent across ECUs.
ADAS_POSITIVE_RESPONSE = b"\x50"
ADAS_TESTER_PRESENT = bytes([0x02, 0x3e, 0x00]) + bytes(5)
ADAS_TESTER_PRESENT_INTERVAL_S = 2.0
# The unit stops its regular transmissions before it answers the session request,
# which takes ~0.3 s on a ZE1, so the stock 0.1 s query timeout is far too short.
ADAS_SESSION_TIMEOUT_S = 1.0
# Window used to confirm the unit went quiet when the answer itself was missed.
ADAS_SILENCE_WINDOW_S = 0.3
# How long CRUISE_STATE has to keep arriving on the ADAS segment before the unit is
# considered back. A single frame is not enough: while the harness relay is still
# closed, our own 0x30F is received back on that segment, and the relay only opens a
# few ms after ControlsReady, i.e. right around our first frame.
ADAS_RESUME_CONFIRM_S = 0.5
# CRUISE_STATE is only 10 Hz, so a single update without it is not "silence". Consider
# the ADAS alive while a frame has arrived within this window.
ADAS_ALIVE_TIMEOUT_S = 0.3

# Takeover timing. The car latches an ACC inhibit (0x239 byte 4 bit 7) when the
# ADAS' V-CAN messages go quiet for ~0.25 s, and that latch survives the rest of the
# drive, so the takeover must never create such a gap. Until the harness relay has
# switched to car safety mode (a moment after ControlsReady) the panda is still a
# passive elm327 tap that drops every non-0x6xx/0x7xx transmit, so silencing the
# ADAS then leaves the car staring at silence. Instead we emulate the ADAS' V-CAN
# traffic from the first onroad cycle and only silence the unit after this warm-up,
# at which point it sits on the isolated ADAS-side bus and its silence never reaches
# the car.
TAKEOVER_WARMUP_S = 0.5
TAKEOVER_TIMEOUT_S = 8.0
ADAS_SESSION_RETRY_INTERVAL_S = 0.2

# Leaving the programming session faults the car until it is restarted, so the
# session is opened once and kept alive with tester present while onroad.
#: None = not attempted / in progress, True = ADAS silenced, False = takeover failed
adas_disabled: bool | None = None
#: Set by the controller once it has started requesting the programming session, so
#: CarState knows ADAS silence from then on means the takeover actually worked.
takeover_started: bool = False

# The ADAS request frames live on Chassis CAN 2, the only bus both the ADAS and
# the chassis control module are on.
CHASSIS_BUS = 1
# 0x180/0x239 are forwarded by the ADAS from V-CAN onto the chassis bus.
V_CAN_BUS = 0

# 0x2B0 T: higher = more deceleration. accel->T breakpoints are calibrated from
# stock ICC logs of this car (wheel-speed acceleration vs T, 160 ms of drivetrain
# lag removed). Alpha tuning, expected to move with the car.
ACCEL_BP = [-0.70, -0.50, -0.20, -0.03, 0.10, 0.30, 0.81, 1.15, 1.45]
T_BP = [2775, 2725, 2625, 2575, 2525, 2475, 2375, 2275, 2175]
PROPILOT_ACCEL_MIN = ACCEL_BP[0]   # below this regen cannot do it alone -> friction brake
ACCEL_MIN = -3.0
ACCEL_MAX = ACCEL_BP[-1]
PROPILOT_INACTIVE_T = 2595         # stock idle request
PROPILOT_BRAKE_T = 3415            # stock "friction brake" marker
# 0x2B0 d7 is a 2-bit value with its complement in the upper two bits. Stock pins it while
# the request is not doing anything and rolls it every frame while it is driving the car.
AUX_IDLE = 0
AUX_BRAKE = 2
PROPILOT_T_MIN = 2100              # panda NISSAN_LEAF_T_MIN: most acceleration allowed

BRAKE_PRESSURE_MAX = 659           # stock ceiling, 0.5-count units
BRAKE_PRESSURE_GAIN = 264.0        # counts per m/s^2 below the regen limit
# Open-loop pressure alone cannot track the request at walking pace: the hydraulic brake is
# very weak below ~120 counts and the regen/regen-cutoff changes with slope and conditions.
# Drive 12 requested 0.3-0.6 m/s^2 at ~4 kph and got ~0.1 (the car coasted for a second),
# then the car stopped with a ~2 m/s^2 lurch at ~1 kph. Trim the friction pressure on the
# measured acceleration while braking at low speed so the delivered decel follows the request.
TRIM_V_MAX = 3.0                   # m/s, only trim below this speed
TRIM_V_MIN = 0.4                   # m/s, below this freeze trim; the stop hold takes over soon
TRIM_KP = 150.0                    # counts per m/s^2 of decel error
TRIM_KI = 200.0                    # counts per m/s^2 of decel error per second
TRIM_I_BAND = 0.6                  # m/s^2, only integrate inside this error band (anti-windup)
TRIM_KP_MAX = 250.0                # counts, cap on the proportional correction
TRIM_MIN = -120.0                  # counts, how far the trim may cut the model pressure
TRIM_MAX = 150.0                   # counts, how far the trim may add
TRIM_A_EGO_MIN = -6.0              # m/s^2, ignore implausible speed-filter spikes
# Powertrain creep at walking pace: the Leaf pulls forward against the brake like an
# automatic, so the friction request has to cover it or the car settles into a crawl and never
# crosses the standstill threshold. Fades out above walking pace.
CREEP_ACCEL = 0.25                 # m/s^2 at a standstill
CREEP_V_MAX = 1.5                  # m/s (~5.4 kph), no creep compensation above this
# openpilot's stopping state ramps its decel request to stopAccel (-2 m/s^2); cap what the
# friction brake takes from it so the last moments stay a controlled stop, not a slam.
STOP_DECEL_LIMIT = 0.8             # m/s^2
# Once stopped, hold with a steady pressure instead of following the stopping-state ceiling,
# ramped in from whatever was already applied so the stop stays smooth.
HOLD_PRESSURE = 300.0              # counts, steady friction pressure held at a stop
HOLD_PRESSURE_RAMP = 250.0         # counts/s, rate the hold pressure is built
HOLD_RELEASE_ACCEL = 0.05          # m/s^2, a drive request above this releases the hold
# The ABS wheel speed sensors report 0 below ~1.1 kph, causing the speed filter to invent a
# large deceleration spike right as the stop is finished (and to report a standstill while the
# car is still rolling). The car broadcasts a longitudinal acceleration on 0x292
# (ACCEL.ROUGH_ACCEL, 50 Hz) that remains valid to zero speed; dead-reckon the last ~1 kph
# with it so vEgo/aEgo stay continuous through the stop. The generated DBC scale is nominal,
# so the sensor offset/slope is learned while the wheel speeds are still trustworthy.
STANDSTILL_V = 0.05                # m/s, below this the car counts as stopped
LOW_SPEED_DEAD_RECKON_MAX_V = 0.5  # m/s (~1.8 kph); a dropout above this is a sensor fault
CAR_ACCEL_GAIN = 1.09              # ROUGH_ACCEL reads ~0.92x the real acceleration
CAR_ACCEL_TAU = 0.05               # s, light filter on the accelerometer
CAR_ACCEL_BIAS_TAU = 1.5           # s, track sensor offset / road slope
LOW_SPEED_LAUNCH_ACCEL = 0.3       # m/s^2, start dead-reckoning a launch from standstill
LOW_SPEED_ZERO_TIMEOUT_S = 1.5     # s with all wheels reading 0 before assuming stopped
# Stock announces a standstill on CRUISE_STATE and hands it back with a resume handshake
# (0x18 -> 0x1c -> 0x0c -> 0x08). Both bits are left at zero here: the friction brake holds
# the car at a stop while we keep the normal driving request active.
# Regen fades out at low speed: below REGEN_FADE_HI_KPH the motor can no longer deliver
# PROPILOT_ACCEL_MIN and at a standstill it delivers nothing, so the friction brake has to
# take over the whole request. Measured on stock: pressure while braking has a median of 74
# counts at 10-15 kph and 235 at 0-5 kph. Without this the car creeps at walking pace.
REGEN_FADE_HI_KPH = 12.0
REGEN_FADE_LO_KPH = 2.0

# 0x239/0x180 are re-emitted on the chassis bus at the rates the ADAS used.
CRUISE_THROTTLE_DIV = 2            # every other 100 Hz frame -> 50 Hz
PROPULSION_FEEDBACK_DIV = 1        # every frame -> 100 Hz
CRUISE_STATE_DIV = 10              # -> 10 Hz
ADAS_STATUS_DIV = 2                # -> 50 Hz, ACC status the CCM needs to act
ADAS_HEARTBEAT_DIV = 8             # -> 12.5 Hz, the rate the ADAS sent it at
ADAS_CAMERA_DIV = 8                # -> 12.5 Hz, the front-camera status frames
HUD_DIV = 2                        # -> 50 Hz
HUD_INFO_DIV = 50                  # -> 2 Hz

# The rest of what the ADAS puts on the two buses. Rates are the stock ones.
V_CAN_100HZ_DIV = 1                # 0x108
V_CAN_50HZ_DIV = 2                 # 0x27A, 0x3D0
V_CAN_10HZ_DIV = 10                # 0x4CB, 0x4ED, 0x53E

# 0x21E carries a status byte pair as well: (0x00, 0x00) on a healthy unit, (0xA0, 0x00)
# once it is awake, (0xA2, 0x80) with conventional cruise engaged on a blocked camera.
# d7 is (sum(d0..d6) + 0x20) & 0xFF. We keep the healthy engaged pattern.
ADAS_HEARTBEAT_STATUS = (0x00, 0x00)

# The five front-camera status frames on Chassis CAN 2. Their low-nibble checksum is
# computed over ECU-internal values we cannot reproduce, but with the camera not feeding
# ACC they stop changing, so the stock payloads are replayed verbatim. Recorded from a
# ZE1 with ProPILOT engaged (camera healthy, no lead vehicle); the four payloads of each
# are counter phases 0..3.
ADAS_CAMERA_FRAMES = (
  (0x2CA, ("f11014f81afcdd08", "f11014f81afcdd19", "f11014f81afcdd2a", "f11014f81afcdd3b")),
  (0x2CB, ("0b10000000000006", "0b10000000000017", "0b10000000000028", "0b10000000000039")),
  (0x2CC, ("000000102806", "000000102817", "000000102828", "000000102839")),
  (0x2EC, ("c8c800000005", "c8c800000016", "c8c800000027", "c8c800000038")),
  (0x2EE, ("0002000001001c0f", "0002000001001d10", "0002000001001e11", "0002000001001f12")),
)

# 0x108: only a 16-step counter and its checksum, the latter from a 16-entry table.
ADAS_108_CHECKSUMS = (0x00, 0x85, 0x8F, 0x0A, 0x9B, 0x1E, 0x14, 0x91,
                      0xB3, 0x36, 0x3C, 0xB9, 0x28, 0xAD, 0xA7, 0x22)
# 0x27A: d0:d1 is vehicle speed, d6 = (sum(d0..d5) + 0x7C) & 0xFF.
ADAS_27A_SPEED_SCALE = 34.787      # counts per m/s
ADAS_27A_CHECKSUM_OFFSET = 0x7C
# 0x3D0: also replayed, four counter phases of the stock frame.
ADAS_3D0_FRAMES = ("66c8c066ff08", "66c8c066ff19", "66c8c066ff2a", "66c8c066ff3b")
ADAS_4CB_PAYLOAD = "2820002030002640"   # LKAS_SETTINGS, static for a whole drive
ADAS_53E_STATUS = 0x90                  # 0xD0 = camera faulted/unavailable


def set_adas_disabled(state: bool | None) -> None:
  global adas_disabled, takeover_started
  adas_disabled = state
  if state is None:
    takeover_started = False


def set_takeover_started() -> None:
  global takeover_started
  takeover_started = True


def accel_to_t(accel: float) -> int:
  return int(round(float(np.interp(accel, ACCEL_BP, T_BP))))


def regen_accel_limit(v_ego: float) -> float:
  """Most deceleration regen can still deliver at this speed, m/s^2 (negative)."""
  frac = np.clip((v_ego * 3.6 - REGEN_FADE_LO_KPH) / (REGEN_FADE_HI_KPH - REGEN_FADE_LO_KPH), 0.0, 1.0)
  return float(PROPILOT_ACCEL_MIN * frac)


def creep_accel(v_ego: float) -> float:
  """Forward acceleration from the powertrain's creep function at this speed, m/s^2."""
  return float(np.interp(abs(v_ego), [0.0, CREEP_V_MAX], [CREEP_ACCEL, 0.0]))


def accel_to_brake_pressure(accel: float, v_ego: float) -> int:
  """Friction-brake request that covers whatever regen and creep cannot deliver at this speed."""
  friction_accel = regen_accel_limit(v_ego) - accel + creep_accel(v_ego)
  pressure = max(0.0, friction_accel) * BRAKE_PRESSURE_GAIN
  return int(round(min(pressure, BRAKE_PRESSURE_MAX)))


def create_adas_heartbeat(counter: int) -> CanData:
  """0x21E: the ADAS' keep-alive on Chassis CAN 2. d6 = 2-bit counter, d7 is the byte
  sum of d0..d6 plus 0x20, measured on stock."""
  dat = bytearray(8)
  dat[0], dat[1] = ADAS_HEARTBEAT_STATUS
  dat[6] = counter & 0x3
  dat[7] = (sum(dat[:7]) + 0x20) & 0xFF
  return CanData(0x21E, bytes(dat), CHASSIS_BUS)


def create_adas_camera_msgs(counter: int) -> list[CanData]:
  step = counter % 4
  return [CanData(addr, bytes.fromhex(frames[step]), CHASSIS_BUS) for addr, frames in ADAS_CAMERA_FRAMES]


def create_adas_108(counter: int) -> CanData:
  return CanData(0x108, bytes([0x00, counter & 0xF, ADAS_108_CHECKSUMS[counter & 0xF]]), V_CAN_BUS)


def create_adas_27a(counter: int, v_ego: float, brake: bool) -> CanData:
  speed = max(0, min(int(round(v_ego * ADAS_27A_SPEED_SCALE)), 0xFFFF))
  dat = bytearray(7)
  dat[0] = (speed >> 8) & 0xFF
  dat[1] = speed & 0xFF
  dat[2] = 0x4D
  dat[3] = 0x20 if brake else 0x00
  dat[5] = counter & 0xF
  dat[6] = (sum(dat[:6]) + ADAS_27A_CHECKSUM_OFFSET) & 0xFF
  return CanData(0x27A, bytes(dat), V_CAN_BUS)


def create_adas_3d0(counter: int) -> CanData:
  return CanData(0x3D0, bytes.fromhex(ADAS_3D0_FRAMES[counter % 4]), V_CAN_BUS)


def create_adas_4cb() -> CanData:
  return CanData(0x4CB, bytes.fromhex(ADAS_4CB_PAYLOAD), V_CAN_BUS)


def create_adas_4ed(counter: int) -> CanData:
  dat = bytearray(5)
  dat[0] = 0x0A
  dat[1] = 0x0A
  dat[2] = 0x01
  dat[3] = 0x64
  dat[4] = ((counter & 0x3) << 4) | (counter & 0x3)
  return CanData(0x4ED, bytes(dat), V_CAN_BUS)


def create_adas_53e() -> CanData:
  return CanData(0x53E, bytes([ADAS_53E_STATUS]), V_CAN_BUS)


def create_tester_present() -> CanData:
  return CanData(ADAS_ECU_ADDR, ADAS_TESTER_PRESENT, ADAS_TESTER_PRESENT_BUS)


def create_session_request() -> CanData:
  """Open the ADAS programming session. Sent on the ADAS-side bus once the harness
  relay has switched to car safety mode, i.e. after TAKEOVER_WARMUP_S."""
  dat = bytes([len(ADAS_SESSION_REQUEST)]) + ADAS_SESSION_REQUEST
  return CanData(ADAS_ECU_ADDR, dat.ljust(8, b"\x00"), ADAS_TESTER_PRESENT_BUS)


def create_accel_command(t: int, counter: int, active: bool, state: int, aux: int) -> CanData:
  """0x2B0 propulsion/regen request. `state` is the live ADAS state byte."""
  t = max(PROPILOT_T_MIN, min(int(t), PROPILOT_BRAKE_T))
  inverse = (~t) & 0xFFF
  # d7 holds a 2-bit value protected by its complement in the upper two bits. Stock pins it
  # to AUX_IDLE while the request idles, to AUX_BRAKE while it asks for the friction brake,
  # and rolls it every frame while it is actually driving the car.
  aux &= 0x3
  dat = bytes([
    inverse & 0xFF,
    (((inverse >> 8) & 0xF) << 4) | (t & 0xF),
    (t >> 4) & 0xFF,
    state & 0xFF,
    (0x40 if active else 0x00) | 0x1B,
    0x00,
    ((counter & 0xF) << 4) | 0x0E,
    (aux << 2) | ((~aux) & 0x3),
  ])
  return CanData(0x2B0, dat, CHASSIS_BUS)


def adas_state_byte(cruise_throttle_msg: dict) -> int:
  """0x2B0 STATE, derived from the live car state the ADAS sees in 0x239.

  Measured on stock data: bits 7:6 are 10 with the brake released and 01 with it pressed,
  and bit 5 is CRUISE_THROTTLE.CRUISE_AVAILABLE. That gives exactly four values: 0x8C, 0xAC,
  0x4C and 0x6C. Any other value makes the car drop cruise availability (0x239 unsure1 = 40)
  and, if it happens while ACC is engaged, latch its fault state (unsure1 = 46).
  """
  state = 0x0C
  state |= 0x40 if cruise_throttle_msg.get("USER_BRAKE_PRESSED", 0) else 0x80
  state |= int(bool(cruise_throttle_msg.get("CRUISE_AVAILABLE", 0))) << 5
  return state


def create_brake_command(pressure: int, counter: int, active: bool, brake_mode: bool) -> CanData:
  """0x1C3 friction-brake request, pressure in 0.5-count units."""
  pressure = max(0, min(int(pressure), BRAKE_PRESSURE_MAX))
  dat = bytearray(8)
  dat[0] = (pressure >> 4) & 0x3F
  dat[1] = (pressure & 0xF) << 4
  dat[4] = 0x64
  dat[5] = (0x80 if active else 0) | (0x04 if brake_mode else 0) | (counter & 0x3)
  dat[6] = 0xFF
  dat[7] = (0x01 + 0xC3 + sum(dat[:7])) & 0xFF
  return CanData(0x1C3, bytes(dat), CHASSIS_BUS)


def create_adas_status(packer, engaged: bool, available: bool, counter: int):
  """0x28F: the ADAS telling the CCM that ACC is engaged. Only the ADAS talks to the
  CCM on Chassis CAN 2, so without this the CCM ignores the 0x2B0/0x1C3 requests."""
  values = {
    "SET_ME_0X00_B0": 0,
    "SET_ME_0X00_B1": 0,
    "SET_ME_0X04": 1,
    "ACC_ENGAGED": int(engaged),
    "AVAILABLE": int(available),
    "SET_ME_0X40": 1,
    "COUNTER": counter % 4,
    "SET_ME_0X80": 1,
  }
  return packer.make_can_msg("ADAS_STATUS", CHASSIS_BUS, values)


def create_cruise_state(packer, enabled: bool, counter: int):
  values = {
    "CRUISE_ENABLED": int(enabled),
    "CRUISE_STANDSTILL": 0,
    "CRUISE_RESUME": 0,
    "COUNTER": counter % 16,
  }
  dat = packer.make_can_msg("CRUISE_STATE", V_CAN_BUS, values)[1]
  values["CHECKSUM"] = nissan_checksum(dat[:2])
  return packer.make_can_msg("CRUISE_STATE", V_CAN_BUS, values)


def create_hud(packer, enabled: bool, available: bool, lat_active: bool, set_speed_kph: float,
               hud_control, speed_mph: bool):
  """ProPILOT HUD (0x2B1). Field values mirror the states observed on a stock ZE1."""
  values = {}
  if available:
    # speed-set icon on, 3 distance bars, ProPILOT standby
    values.update({"SPEED_SET_ICON": 1, "FOLLOW_DISTANCE": int(np.clip(hud_control.leadDistanceBars, 1, 3)),
                   "unknown02": 3, "unknown28": 1})
  else:
    values.update({"SPEED_SET_ICON": 0, "FOLLOW_DISTANCE": 0, "unknown02": 1, "unknown28": 0})

  if enabled:
    values["unknown05"] = 2
    values["unknown59"] = 12

  if hud_control.leadVisible:
    values["LEAD_CAR"] = 1

  if lat_active:
    values["LEFT_LANE_GREEN"] = int(hud_control.leftLaneVisible)
    values["RIGHT_LANE_GREEN"] = int(hud_control.rightLaneVisible)
  values["LARGE_STEERING_WHEEL_ICON"] = 2 if lat_active else 0

  if enabled and set_speed_kph > 0:
    display = set_speed_kph * (0.621371 if speed_mph else 1.0)
    values["SET_SPEED"] = float(min(round(display), 253))
  elif available:
    values["SET_SPEED"] = 254.  # 0xFF raw: ProPILOT on, no set speed
  else:
    values["SET_SPEED"] = -1.  # 0x00 raw: ProPILOT off

  # constant stock bytes: b2 = 0x54, b6 = 0x1e
  values["unknown08"] = 0x15
  values["unknown55"] = 0x1E

  return packer.make_can_msg("PROPILOT_HUD", V_CAN_BUS, values)


def create_hud_info(packer, steer_hud_alert: bool):
  values = {"HANDS_ON_WHEEL_WARNING": int(steer_hud_alert), "unknown55": 1}
  return packer.make_can_msg("PROPILOT_HUD_INFO_MSG", V_CAN_BUS, values)


def create_cruise_throttle_msg(packer, cruise_throttle_msg: dict, counter: int):
  """Forward 0x239 onto the chassis bus, re-stamping the ADAS's own 2-bit counter in b4.

  Stock only relays the driver-brake bit of b4; every other bit is replaced by the
  ADAS' own counter. In particular the car's bit 7 must not be passed through: it is
  the ACC-inhibit flag the car sets when the ADAS goes quiet.
  """
  values = dict(cruise_throttle_msg)
  for sig in ("unknown_b4_2", "unknown_b4_3", "unknown_b4_4", "unknown_b4_6", "unknown_b4_7"):
    values[sig] = 0
  values["COUNTER"] = counter % 4
  return packer.make_can_msg("CRUISE_THROTTLE", CHASSIS_BUS, values)


def create_propulsion_feedback_msg(packer, propulsion_feedback_msg: dict):
  """Forward 0x180 onto the chassis bus verbatim."""
  return packer.make_can_msg("PROPULSION_FEEDBACK", CHASSIS_BUS, propulsion_feedback_msg)


class LeafLongState:
  """Emulated ACC/ProPILOT state: engagement and set speed from the wheel buttons.

  Replaces everything the ADAS used to provide to openpilot through CRUISE_STATE
  and the ProPILOT HUD once it is silenced.
  """
  LONG_PRESS_FRAMES = int(0.5 * 100)   # 100 Hz car state
  # The set speed the car accepts is PROPILOT_HUD.SET_SPEED, raw 1..254 -> 0..253 (raw 0 is
  # "off", 255 is "on, no set speed"). Use that whole range instead of the stock ProPILOT
  # floor; openpilot's own V_CRUISE_MAX (145) still caps the actual control target.
  MIN_SET_SPEED_KPH = 0.
  MAX_SET_SPEED_KPH = 253.

  def __init__(self):
    self.enabled = False
    self.available = False
    self.v_cruise_kph = 0.
    self.v_cruise_last_kph = 0.

    self._button_prev = {}
    self._button_frames = {}
    self._pending_adjust = None

  def _button(self, msg: dict, name: str) -> bool:
    return bool(msg.get(f"{name}_BUTTON", 0))

  def update(self, cruise_throttle_msg: dict, v_ego: float, brake_pressed: bool, force_cancel: bool) -> None:
    buttons = {b: self._button(cruise_throttle_msg, b) for b in ("SET", "RES", "CANCEL")}

    if buttons["CANCEL"] and not self._button_prev.get("CANCEL", False):
      self._cancel()

    if brake_pressed and self.enabled:
      self._cancel()

    if force_cancel and self.enabled:
      self._cancel()

    # ProPILOT on/off is the car's own CRUISE_AVAILABLE bit, which the VCM toggles from the
    # ProPILOT button. Mirroring the button here would lead the car by a few frames and make
    # openpilot request lateral before the panda sees acc_main go high, so keep one source.
    self.available = bool(cruise_throttle_msg.get("CRUISE_AVAILABLE", 0))
    if not self.available:
      self._cancel()

    v_ego_kph = v_ego * 3.6

    for name, pressed in buttons.items():
      prev = self._button_prev.get(name, False)
      if pressed:
        self._button_frames[name] = self._button_frames.get(name, 0) + 1
        if not prev:
          if name in ("SET", "RES"):
            self._on_press(name, v_ego_kph)
      else:
        if prev and name in ("SET", "RES"):
          self._on_release(name)
        self._button_frames[name] = 0
      self._button_prev[name] = pressed

  def _on_press(self, name: str, v_ego_kph: float) -> None:
    if not self.enabled:
      if not self.available:
        return
      if name == "SET":
        self.v_cruise_kph = float(np.clip(max(v_ego_kph, self.MIN_SET_SPEED_KPH),
                                          self.MIN_SET_SPEED_KPH, self.MAX_SET_SPEED_KPH))
      else:
        if self.v_cruise_last_kph <= 0.:
          return
        self.v_cruise_kph = self.v_cruise_last_kph
      self.enabled = True
    else:
      self._pending_adjust = name

  def _on_release(self, name: str) -> None:
    if self._pending_adjust is None:
      return
    if self._pending_adjust == name:
      delta = 5 if self._button_frames.get(name, 0) >= self.LONG_PRESS_FRAMES else 1
      delta *= 1 if name == "RES" else -1
      self.v_cruise_kph = float(np.clip(self.v_cruise_kph + delta,
                                        self.MIN_SET_SPEED_KPH, self.MAX_SET_SPEED_KPH))
      self.v_cruise_last_kph = self.v_cruise_kph
    self._pending_adjust = None

  def _cancel(self) -> None:
    if self.enabled:
      self.v_cruise_last_kph = self.v_cruise_kph
    self.enabled = False
    self._pending_adjust = None


def adas_silent(can_recv: CanRecvCallable, duration: float = ADAS_SILENCE_WINDOW_S) -> bool:
  """Whether nothing at all is being received on the ADAS' own V-CAN segment."""
  end = time.monotonic() + duration
  while time.monotonic() < end:
    for packets in can_recv(wait_for_one=True) or []:
      for msg in packets:
        if msg.src == ADAS_TESTER_PRESENT_BUS:
          return False
  return True


def init_adas(can_recv: CanRecvCallable, can_send: CanSendCallable) -> bool:
  """Open the ADAS programming session. Returns True when the unit stopped sending."""
  from opendbc.car.carlog import carlog

  carlog.warning("Nissan Leaf: silencing ADAS unit for alpha longitudinal")
  try:
    query = IsoTpParallelQuery(can_send, can_recv, ADAS_SESSION_BUS, [ADAS_ECU_ADDR],
                               [ADAS_SESSION_REQUEST], [ADAS_POSITIVE_RESPONSE], response_offset=0x20)
    ok = bool(query.get_data(ADAS_SESSION_TIMEOUT_S))
  except Exception:
    carlog.exception("Nissan Leaf: ADAS session request failed")
    ok = False

  if not ok:
    # The unit answers only after it has shut its own transmissions down, so a missed
    # response can still mean the takeover worked. Silence is what actually matters:
    # an ADAS that is still talking means the request was not accepted.
    ok = adas_silent(can_recv)
    carlog.warning(f"Nissan Leaf: no session response, ADAS {'silent' if ok else 'still transmitting'}")

  set_adas_disabled(ok)
  if not ok:
    carlog.error("Nissan Leaf: could not silence the ADAS unit, not enabling longitudinal")
  return ok


def deinit_adas(can_recv: CanRecvCallable, can_send: CanSendCallable) -> None:
  """Best effort: hand the ADAS back its default session."""
  try:
    query = IsoTpParallelQuery(can_send, can_recv, ADAS_SESSION_BUS, [ADAS_ECU_ADDR],
                               [ADAS_DEFAULT_REQUEST], [ADAS_POSITIVE_RESPONSE], response_offset=0x20)
    query.get_data(ADAS_SESSION_TIMEOUT_S)
  except Exception:
    pass
  set_adas_disabled(None)
