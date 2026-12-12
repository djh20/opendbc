#!/usr/bin/env python3
import unittest

from opendbc.car.nissan.values import CarControllerParams, NissanSafetyFlags
from opendbc.sunnypilot.car.nissan.values import NissanSafetyFlagsSP
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import CANPackerSafety, make_msg
class TestNissanSafety(common.CarSafetyTest, common.AngleSteeringSafetyTest):

  DBC = "nissan_x_trail_2017_generated"
  SAFETY_MODEL = CarParams.SafetyModel.nissan

  TX_MSGS = [[0x169, 0], [0x2b1, 0], [0x4cc, 0], [0x20b, 2], [0x280, 2]]
  GAS_PRESSED_THRESHOLD = 3
  RELAY_MALFUNCTION_ADDRS = {0: (0x169, 0x2b1, 0x4cc), 2: (0x20b,)}
  FWD_BLACKLISTED_ADDRS = {0: [0x20b], 2: [0x169, 0x2b1, 0x4cc]}

  EPS_BUS = 0
  CRUISE_BUS = 2
  ACC_MAIN_BUS = 1

  # Angle control limits
  STEER_ANGLE_MAX = 600  # deg, reasonable limit
  DEG_TO_CAN = 100

  ANGLE_RATE_BP = [0., 5., 15.]
  ANGLE_RATE_UP = [5., .8, .15]  # windup limit
  ANGLE_RATE_DOWN = [5., 3.5, .4]  # unwind limit

  def _angle_cmd_msg(self, angle: float, enabled: bool):
    values = {"DESIRED_ANGLE": angle, "LKA_ACTIVE": 1 if enabled else 0}
    return self.packer.make_can_msg_safety("LKAS", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"STEER_ANGLE": angle}
    return self.packer.make_can_msg_safety("STEER_TORQUE_SENSOR", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"CRUISE_ENABLED": enable}
    return self.packer.make_can_msg_safety("CRUISE_STATE", self.CRUISE_BUS, values)

  def _speed_msg(self, speed):
    values = {"WHEEL_SPEED_%s" % s: speed * 3.6 for s in ["RR", "RL"]}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS_REAR", self.EPS_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"USER_BRAKE_PRESSED": brake}
    return self.packer.make_can_msg_safety("DOORS_LIGHTS", self.EPS_BUS, values)

  def _user_gas_msg(self, gas):
    values = {"GAS_PEDAL": gas}
    return self.packer.make_can_msg_safety("GAS_PEDAL", self.EPS_BUS, values)

  def _acc_state_msg(self, main_on):
    values = {"CRUISE_ON": main_on}
    return self.packer.make_can_msg_safety("PRO_PILOT", self.ACC_MAIN_BUS, values)

  def _acc_button_cmd(self, cancel=0, propilot=0, flw_dist=0, _set=0, res=0):
    no_button = not any([cancel, propilot, flw_dist, _set, res])
    values = {"CANCEL_BUTTON": cancel, "PROPILOT_BUTTON": propilot,
              "FOLLOW_DISTANCE_BUTTON": flw_dist, "SET_BUTTON": _set,
              "RES_BUTTON": res, "NO_BUTTON_PRESSED": no_button}
    return self.packer.make_can_msg_safety("CRUISE_THROTTLE", self.CRUISE_BUS, values)

  def test_acc_buttons(self):
    btns = [
      ("cancel", True),
      ("propilot", True),
      ("flw_dist", True),
      ("_set", True),
      ("res", True),
      (None, True),
    ]
    for controls_allowed in (True, False):
      for btn, should_tx in btns:
        self.safety.set_controls_allowed(controls_allowed)
        args = {} if btn is None else {btn: 1}
        tx = self._tx(self._acc_button_cmd(**args))
        self.assertEqual(tx, should_tx)

  def test_lkas_max_torque(self):
    # the EPS torque limit the LKAS msg sets is at most what openpilot sends, which the driver can easily overpower
    for enabled in (True, False):
      self.safety.set_controls_allowed(enabled)
      for raw in range(256):
        values = {"DESIRED_ANGLE": 0, "LKA_ACTIVE": enabled, "MAX_TORQUE": raw * 0.01}
        should_tx = raw * 0.01 <= CarControllerParams.LKAS_MAX_TORQUE
        self.assertEqual(should_tx, self._tx(self.packer.make_can_msg_safety("LKAS", 0, values)), raw)


class TestNissanSafetyAltEpsBus(TestNissanSafety):
  """Altima uses different buses"""
  SAFETY_PARAM = NissanSafetyFlags.ALT_EPS_BUS

  TX_MSGS = [[0x169, 0], [0x2b1, 0], [0x4cc, 0], [0x20b, 1]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x169, 0x2b1, 0x4cc)}
  FWD_BLACKLISTED_ADDRS = {2: [0x169, 0x2b1, 0x4cc]}

  EPS_BUS = 1
  CRUISE_BUS = 1
  ACC_MAIN_BUS = 2

class TestNissanLeafSafety(TestNissanSafety):

  DBC = "nissan_leaf_2018_generated"

  TX_MSGS = [[0x169, 0], [0x2b1, 0], [0x4cc, 0], [0x239, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x169, 0x2b1, 0x4cc), 2: (0x239,)}
  FWD_BLACKLISTED_ADDRS = {0: [0x239], 2: [0x169, 0x2b1, 0x4cc]}

  def setUp(self):
    self.packer = CANPackerSafety("nissan_leaf_2018_generated")
    self.safety = libsafety_py.libsafety
    self._safety_param_sp = NissanSafetyFlagsSP.LEAF
    self.safety.set_current_safety_param_sp(self._safety_param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.nissan, 0)
    self.safety.init_tests()

  def _user_brake_msg(self, brake):
    values = {"USER_BRAKE_PRESSED": brake}
    return self.packer.make_can_msg_safety("CRUISE_THROTTLE", 0, values)

  def _user_gas_msg(self, gas):
    values = {"GAS_PEDAL": gas}
    return self.packer.make_can_msg_safety("CRUISE_THROTTLE", 0, values)

  def _acc_state_msg(self, main_on):
    values = {"CRUISE_AVAILABLE": main_on}
    return self.packer.make_can_msg_safety("CRUISE_THROTTLE", 0, values)

  def test_acc_buttons(self):
    # Leaf uses continuous CRUISE_THROTTLE forwarding (relay replacement),
    # no button check in safety — all buttons pass through
    btns = [
      ("cancel", True),
      ("propilot", True),
      ("flw_dist", True),
      ("_set", True),
      ("res", True),
      (None, True),
    ]
    for controls_allowed in (True, False):
      for btn, should_tx in btns:
        self.safety.set_controls_allowed(controls_allowed)
        args = {} if btn is None else {btn: 1}
        tx = self._tx(self._acc_button_cmd(**args))
        self.assertEqual(tx, should_tx)


class TestNissanLeafLongSafety(TestNissanLeafSafety):
  """Leaf with alpha longitudinal: the ADAS unit is silenced and openpilot emulates
  its propulsion/regen and friction-brake requests on the chassis bus."""

  TX_MSGS = [[0x169, 0], [0x2b1, 0], [0x4cc, 0], [0x30f, 0], [0x75d, 2],
             [0x108, 0], [0x27a, 0], [0x3d0, 0], [0x4cb, 0], [0x4ed, 0], [0x53e, 0],
             [0x180, 1], [0x239, 1], [0x2b0, 1], [0x1c3, 1], [0x28f, 1], [0x21e, 1],
             [0x2ca, 1], [0x2cb, 1], [0x2cc, 1], [0x2ec, 1], [0x2ee, 1]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x169, 0x2b1, 0x4cc, 0x30f, 0x108, 0x27a, 0x3d0, 0x4cb, 0x4ed, 0x53e),
                             1: (0x180, 0x239, 0x2b0, 0x1c3, 0x28f, 0x21e, 0x2ca, 0x2cb, 0x2cc, 0x2ec, 0x2ee)}
  FWD_BLACKLISTED_ADDRS = {2: [0x169, 0x2b1, 0x4cc, 0x30f, 0x108, 0x27a, 0x3d0, 0x4cb, 0x4ed, 0x53e]}

  CHASSIS_BUS = 1
  CRUISE_BUS = 1
  T_MIN = 2100
  T_MAX = 3415
  T_INACTIVE = 2595
  MAX_BRAKE = 659

  def setUp(self):
    self.packer = CANPackerSafety("nissan_leaf_2018_generated")
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(NissanSafetyFlagsSP.LEAF | NissanSafetyFlagsSP.LEAF_LONG)
    self.safety.set_safety_hooks(CarParams.SafetyModel.nissan, 0)
    self.safety.init_tests()

  def _cruise_state_msg(self, enabled):
    # the emulated ADAS CRUISE_STATE: bit 3 is cruise engaged
    return make_msg(0, 0x30f, 3, bytes([0x08 if enabled else 0x00, 0x00, 0x00]))

  def test_enable_control_allowed_from_cruise(self):
    self._tx(self._cruise_state_msg(False))
    self.assertFalse(self.safety.get_controls_allowed())
    self._tx(self._cruise_state_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_disable_control_allowed_from_cruise(self):
    self.safety.set_controls_allowed(True)
    self._tx(self._cruise_state_msg(False))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cruise_engaged_prev(self):
    for engaged in (True, False):
      self._tx(self._cruise_state_msg(engaged))
      self.assertEqual(engaged, self.safety.get_cruise_engaged_prev())
      self._tx(self._cruise_state_msg(not engaged))
      self.assertEqual(not engaged, self.safety.get_cruise_engaged_prev())

  def _accel_dat(self, command, active=True, counter=0):
    t = int(command)
    inverse = (~t) & 0xFFF
    aux = 2 if t == self.T_MAX else 0
    return bytes([
      inverse & 0xFF,
      (((inverse >> 8) & 0xF) << 4) | (t & 0xF),
      (t >> 4) & 0xFF,
      0xAC,
      (0x40 if active else 0x00) | 0x1B,
      0x00,
      ((counter & 0xF) << 4) | 0x0E,
      (aux << 2) | ((~aux) & 0x3),
    ])

  def _accel_msg(self, command, active=True, counter=0):
    return make_msg(self.CHASSIS_BUS, 0x2b0, 8, self._accel_dat(command, active, counter))

  def _brake_dat(self, pressure, active=True, brake_mode=False, counter=0):
    pressure = int(pressure)
    dat = bytearray(8)
    dat[0] = (pressure >> 4) & 0x3F
    dat[1] = (pressure & 0xF) << 4
    dat[4] = 0x64
    dat[5] = (0x80 if active else 0) | (0x04 if brake_mode else 0) | (counter & 0x3)
    dat[6] = 0xFF
    dat[7] = (0x01 + 0xC3 + sum(dat[:7])) & 0xFF
    return bytes(dat)

  def _brake_msg(self, pressure, active=True, brake_mode=False, counter=0):
    return make_msg(self.CHASSIS_BUS, 0x1c3, 8, self._brake_dat(pressure, active, brake_mode, counter))

  def test_leaf_long_gas_limits(self):
    self.safety.set_controls_allowed(True)
    for command in range(0, 4096, 32):
      should_tx = self.T_MIN <= command <= self.T_MAX
      self.assertEqual(should_tx, self._tx(self._accel_msg(command)), msg=f"T={command}")

  def test_leaf_long_brake_limits(self):
    self.safety.set_controls_allowed(True)
    for pressure in range(0, 1024, 16):
      should_tx = pressure <= self.MAX_BRAKE
      self.assertEqual(should_tx, self._tx(self._brake_msg(pressure, active=pressure > 0)),
                       msg=f"pressure={pressure}")

  def test_leaf_long_inverse_copy(self):
    self.safety.set_controls_allowed(True)
    dat = bytearray(self._accel_dat(2400))
    dat[0] ^= 0x01
    self.assertFalse(self._tx(make_msg(self.CHASSIS_BUS, 0x2b0, 8, bytes(dat))))

  def test_leaf_long_brake_reserved_bits(self):
    # bits 7:6 of the first byte are unused by the stock encoder
    self.safety.set_controls_allowed(True)
    dat = bytearray(self._brake_dat(0, active=False))
    dat[0] |= 0x40
    dat[7] = (0x01 + 0xC3 + sum(dat[:7])) & 0xFF
    self.assertFalse(self._tx(make_msg(self.CHASSIS_BUS, 0x1c3, 8, bytes(dat))))

  def test_leaf_long_brake_checksum(self):
    self.safety.set_controls_allowed(True)
    dat = bytearray(self._brake_dat(200))
    dat[7] ^= 0x01
    self.assertFalse(self._tx(make_msg(self.CHASSIS_BUS, 0x1c3, 8, bytes(dat))))

  def test_leaf_long_disengaged_is_neutral(self):
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(self._accel_msg(self.T_INACTIVE, active=False)))
    self.assertTrue(self._tx(self._brake_msg(0, active=False)))
    self.assertFalse(self._tx(self._accel_msg(2400, active=False)))
    self.assertFalse(self._tx(self._brake_msg(200, active=False)))

  def test_leaf_long_brake_requires_long_allowed(self):
    # only the neutral, inactive request may go out while openpilot may not actuate
    self.safety.set_controls_allowed(True)
    self.safety.set_gas_pressed_prev(True)
    self.assertTrue(self._tx(self._brake_msg(0, active=False)))
    self.assertFalse(self._tx(self._brake_msg(0, active=True)))
    self.assertFalse(self._tx(self._brake_msg(200, active=False)))
    self.assertFalse(self._tx(self._brake_msg(200, active=True)))

  def test_leaf_long_adas_status(self):
    self.safety.set_controls_allowed(True)
    # stock shape: b2 bit6 engaged, b3 bit4 available, b4 is 0x80 | counter
    for engaged in (False, True):
      for available in (False, True):
        for counter in range(4):
          dat = bytes([0x00, 0x00, 0x04 | (0x40 if engaged else 0),
                       0x40 | (0x10 if available else 0), 0x80 | counter])
          self.assertTrue(self._tx(make_msg(self.CHASSIS_BUS, 0x28f, 5, dat)))
    # the flags and the counter are all that may move
    for dat in (bytes([0x01, 0x00, 0x44, 0x50, 0x80]), bytes([0x00, 0x01, 0x44, 0x50, 0x80]),
                bytes([0x00, 0x00, 0x40, 0x50, 0x80]),
                bytes([0x00, 0x00, 0x44, 0x10, 0x80]), bytes([0x00, 0x00, 0x44, 0x50, 0x00]),
                bytes([0x00, 0x00, 0x44, 0x50, 0x84])):
      self.assertFalse(self._tx(make_msg(self.CHASSIS_BUS, 0x28f, 5, dat)), dat.hex())
    # chassis bus only
    for bus in (0, 2):
      self.assertFalse(self._tx(make_msg(bus, 0x28f, 5, bytes([0, 0, 0x44, 0x50, 0x80]))))

  def test_leaf_long_heartbeat(self):
    self.safety.set_controls_allowed(True)
    for counter in range(4):
      dat = bytes([0, 0, 0, 0, 0, 0, counter, 0x20 | counter])
      self.assertTrue(self._tx(make_msg(self.CHASSIS_BUS, 0x21e, 8, dat)), dat.hex())
    # nothing but the counter may move: body stays zero, d7 is 0x20 | counter
    for dat in (bytes([0x01, 0, 0, 0, 0, 0, 0, 0x20]), bytes([0, 0, 0, 0, 0, 0, 0, 0x21]),
                bytes([0, 0, 0, 0, 0, 0, 1, 0x20]), bytes([0, 0, 0, 0, 0, 0, 2, 0x23]),
                bytes([0, 0, 0, 0, 0, 0, 4, 0x24])):
      self.assertFalse(self._tx(make_msg(self.CHASSIS_BUS, 0x21e, 8, dat)), dat.hex())
    # chassis bus only
    for bus in (0, 2):
      self.assertFalse(self._tx(make_msg(bus, 0x21e, 8, bytes([0, 0, 0, 0, 0, 0, 0, 0x20]))))

  def test_leaf_long_vcan_status(self):
    self.safety.set_controls_allowed(True)
    vcan_108 = (0x00, 0x85, 0x8F, 0x0A, 0x9B, 0x1E, 0x14, 0x91, 0xB3, 0x36, 0x3C, 0xB9, 0x28, 0xAD, 0xA7, 0x22)
    # 0x108: only the counter and its table checksum move
    for c in range(16):
      self.assertTrue(self._tx(make_msg(0, 0x108, 3, bytes([0x00, c, vcan_108[c]]))))
    for dat in (bytes([0x01, 0x02, vcan_108[2]]), bytes([0x00, 0x02, 0x00]), bytes([0x00, 0x10, vcan_108[0]])):
      self.assertFalse(self._tx(make_msg(0, 0x108, 3, dat)), dat.hex())

    # 0x27A: speed + byte-sum checksum
    def dat27a(speed, counter):
      dat = bytearray([(speed >> 8) & 0xFF, speed & 0xFF, 0x4D, 0x00, 0x00, counter])
      dat.append((sum(dat) + 0x7C) & 0xFF)
      return bytes(dat)

    for c in range(16):
      self.assertTrue(self._tx(make_msg(0, 0x27A, 7, dat27a(500, c))))
    bad = bytearray(dat27a(500, 1))
    bad[6] ^= 0x01
    self.assertFalse(self._tx(make_msg(0, 0x27A, 7, bytes(bad))))
    bad = bytearray(dat27a(500, 1))
    bad[2] = 0x4C
    self.assertFalse(self._tx(make_msg(0, 0x27A, 7, bytes(bad))))
    for idx, value in ((5, 0x10), (3, 0x23), (4, 0x01), (2, 0x4C)):
      bad = bytearray(dat27a(500, 1))
      bad[idx] = value
      # keep the checksum consistent so each field is exercised on its own
      bad[6] = (sum(bad[:6]) + 0x7C) & 0xFF
      self.assertFalse(self._tx(make_msg(0, 0x27A, 7, bytes(bad))), f"{idx=}")
    bad = bytearray(dat27a(500, 1))
    bad[6] ^= 0x01
    self.assertFalse(self._tx(make_msg(0, 0x27A, 7, bytes(bad))))

    # 0x4ED: static body, counter/checksum nibble pair
    for c in range(4):
      self.assertTrue(self._tx(make_msg(0, 0x4ED, 5, bytes([0x0A, 0x0A, 0x01, 0x64, (c << 4) | c]))))
    for dat in (bytes([0x02, 0x0A, 0x01, 0x64, 0x11]), bytes([0x0A, 0x02, 0x01, 0x64, 0x11]),
                bytes([0x0A, 0x0A, 0x02, 0x64, 0x11]), bytes([0x0A, 0x0A, 0x01, 0x65, 0x11]),
                bytes([0x0A, 0x0A, 0x01, 0x64, 0x12])):
      self.assertFalse(self._tx(make_msg(0, 0x4ED, 5, dat)), dat.hex())

    # 0x53E: only the "camera ok" value
    self.assertTrue(self._tx(make_msg(0, 0x53E, 1, bytes([0x90]))))
    self.assertFalse(self._tx(make_msg(0, 0x53E, 1, bytes([0xD0]))))

    # 0x4CB: replayed LKAS settings
    self.assertTrue(self._tx(make_msg(0, 0x4CB, 8, bytes.fromhex("2820002030002640"))))
    good = bytearray.fromhex("2820002030002640")
    for i in range(8):
      bad = bytearray(good)
      bad[i] ^= 0x01
      self.assertFalse(self._tx(make_msg(0, 0x4CB, 8, bytes(bad))), f"{i=}")

    # 0x3D0: replayed, four counter phases only
    for payload in ("66c8c066ff08", "66c8c066ff19", "66c8c066ff2a", "66c8c066ff3b"):
      self.assertTrue(self._tx(make_msg(0, 0x3D0, 6, bytes.fromhex(payload))))
    self.assertFalse(self._tx(make_msg(0, 0x3D0, 6, bytes.fromhex("66c8c066ff09"))))
    self.assertFalse(self._tx(make_msg(0, 0x3D0, 4, bytes.fromhex("66c8c066"))))
    self.assertFalse(self._tx(make_msg(self.CHASSIS_BUS, 0x2CC, 8, bytes.fromhex("0000001028061717"))))
    self.assertFalse(self._tx(make_msg(self.CHASSIS_BUS, 0x2EC, 8, bytes.fromhex("c8c8000000051616"))))

    # all of them belong to bus 0
    for addr, length, dat in ((0x108, 3, bytes([0x00, 0x00, 0x00])), (0x53E, 1, bytes([0x90])),
                              (0x4CB, 8, bytes.fromhex("2820002030002640"))):
      for bus in (1, 2):
        self.assertFalse(self._tx(make_msg(bus, addr, length, dat)))

  def test_leaf_long_camera_frames(self):
    self.safety.set_controls_allowed(True)
    frames = {
      0x2CA: ("f11014f81afcdd08", "f11014f81afcdd19", "f11014f81afcdd2a", "f11014f81afcdd3b"),
      0x2CB: ("0b10000000000006", "0b10000000000017", "0b10000000000028", "0b10000000000039"),
      0x2CC: ("000000102806", "000000102817", "000000102828", "000000102839"),
      0x2EC: ("c8c800000005", "c8c800000016", "c8c800000027", "c8c800000038"),
      0x2EE: ("0002000001001c0f", "0002000001001d10", "0002000001001e11", "0002000001001f12"),
    }
    for addr, payloads in frames.items():
      for payload in payloads:
        self.assertTrue(self._tx(make_msg(self.CHASSIS_BUS, addr, len(payload) // 2, bytes.fromhex(payload))), payload)
      bad = bytearray(bytes.fromhex(payloads[0]))
      bad[-1] ^= 0x01
      self.assertFalse(self._tx(make_msg(self.CHASSIS_BUS, addr, len(bad), bytes(bad))), f"{addr=:#x}")
      # the same payloads are not allowed on the car bus
      self.assertFalse(self._tx(make_msg(0, addr, len(payloads[0]) // 2, bytes.fromhex(payloads[0]))))

  def test_leaf_long_stock_frames(self):
    # golden stock ZE1 frames: idle is neutral, the friction-brake marker is the max request
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(make_msg(self.CHASSIS_BUS, 0x2b0, 8, bytes.fromhex("dc53a2ac1b000e03"))))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(make_msg(self.CHASSIS_BUS, 0x2b0, 8, bytes.fromhex("a827d5ac5b000e09"))))
    self.assertTrue(self._tx(make_msg(self.CHASSIS_BUS, 0x1c3, 8, bytes.fromhex("000000006400ff27"))))

  def test_leaf_long_requires_chassis_bus(self):
    # the same frames on any other bus are not whitelisted
    self.safety.set_controls_allowed(True)
    for bus in (0, 2):
      self.assertFalse(self._tx(make_msg(bus, 0x2b0, 8, self._accel_dat(2400))))
      self.assertFalse(self._tx(make_msg(bus, 0x1c3, 8, self._brake_dat(200))))

  def test_leaf_long_gas_pressed_blocks(self):
    self.safety.set_controls_allowed(True)
    self.safety.set_gas_pressed_prev(True)
    self.assertFalse(self._tx(self._accel_msg(2400)))
    self.assertTrue(self._tx(self._accel_msg(self.T_INACTIVE, active=False)))


if __name__ == "__main__":
  unittest.main()
