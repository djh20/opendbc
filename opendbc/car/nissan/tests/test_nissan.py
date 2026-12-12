import unittest

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, Bus, gen_empty_fingerprint, structs
from opendbc.car.nissan.interface import CarInterface
from opendbc.car.nissan.values import CAR, DBC
from opendbc.car.nissan.nissancan import nissan_checksum
from opendbc.sunnypilot.car.nissan import leaf_long

ButtonType = structs.CarState.ButtonEvent.Type
LongCtrlState = structs.CarControl.Actuators.LongControlState


def _make_interface(alpha_long=True):
  fingerprint = gen_empty_fingerprint()
  CP = CarInterface.get_params(CAR.NISSAN_LEAF, fingerprint, [], alpha_long, False, False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.NISSAN_LEAF, fingerprint, [], alpha_long, False, False)
  return CarInterface(CP, CP_SP)


class TestNissanLeafLong(unittest.TestCase):
  def setUp(self):
    # the ADAS takeover normally happens in CarInterface.init, which needs a panda
    leaf_long.set_adas_disabled(True)
    self.CI = _make_interface()
    self.packer = CANPacker(DBC[CAR.NISSAN_LEAF][Bus.pt])
    self.now = 0
    self.frame_msgs = []

    self.v_ego = 10.0
    self.available = True
    self.set_pressed = 0
    self.res_pressed = 0
    self.propilot_pressed = 0

  def tearDown(self):
    leaf_long.set_adas_disabled(None)

  def _msgs(self):
    speed_kph = self.v_ego * 3.6
    msgs = [
      self.packer.make_can_msg("WHEEL_SPEEDS_REAR", 0, {"WHEEL_SPEED_RR": speed_kph, "WHEEL_SPEED_RL": speed_kph}),
      self.packer.make_can_msg("WHEEL_SPEEDS_FRONT", 0, {"WHEEL_SPEED_FR": speed_kph, "WHEEL_SPEED_FL": speed_kph}),
      self.packer.make_can_msg("STEER_TORQUE_SENSOR", 0, {"STEER_ANGLE": 0., "STEER_TORQUE_DRIVER": 0.}),
      self.packer.make_can_msg("GEARBOX", 0, {"GEAR_SHIFTER": 4}),  # D
      self.packer.make_can_msg("HUD_SETTINGS", 0, {"SPEED_MPH": 0}),
      self.packer.make_can_msg("ESP", 0, {"ESP_DISABLED": 0}),
      self.packer.make_can_msg("PROPULSION_FEEDBACK", 0, {"D": 0.}),
      self.packer.make_can_msg("CRUISE_THROTTLE", 0, {
        "GAS_PEDAL": 0, "GAS_PEDAL_INVERTED": 255, "USER_BRAKE_PRESSED": 0,
        "CRUISE_AVAILABLE": int(self.available),
        "SET_BUTTON": self.set_pressed, "RES_BUTTON": self.res_pressed,
        "PROPILOT_BUTTON": self.propilot_pressed, "CANCEL_BUTTON": 0,
        "NO_BUTTON_PRESSED": int(not any((self.set_pressed, self.res_pressed, self.propilot_pressed))),
      }),
    ]
    return msgs

  def _step(self, cc=None, cc_sp=None):
    self.CI.update([(self.now, self._msgs())])
    if cc is None:
      cc = structs.CarControl()
    _, can_sends = self.CI.apply(cc.as_reader(), cc_sp or structs.CarControlSP(), self.now)
    self.now += int(DT_CTRL * 1e9)
    return can_sends

  def _press(self, frames=5):
    """Hold SET for `frames` 100 Hz ticks."""
    for _ in range(frames):
      self.set_pressed = 1
      self._step()
    self.set_pressed = 0
    self._step()

  def test_propilot_button_makes_cruise_available(self):
    self.available = False
    self._step()
    self.assertFalse(self.CI.CS.out.cruiseState.available)

    self.propilot_pressed = 1
    self._step()
    self.propilot_pressed = 0
    self._step()
    self.assertTrue(self.CI.CS.out.cruiseState.available)

  def test_set_engages_and_adjusts_set_speed(self):
    self._step()
    self._press()  # SET from standstill-free 36 km/h -> engage at 36
    self.assertTrue(self.CI.CS.out.cruiseState.enabled)
    self.assertAlmostEqual(self.CI.CS.out.cruiseState.speed, 36 * 0.27778, places=2)

    v_cruise = self.CI.CS.out.cruiseState.speed
    self._press(frames=5)  # short SET press -> -1 km/h
    self.assertAlmostEqual(self.CI.CS.out.cruiseState.speed, v_cruise - 1 * 0.27778, places=2)

    v_cruise = self.CI.CS.out.cruiseState.speed
    self._press(frames=leaf_long.LeafLongState.LONG_PRESS_FRAMES + 5)  # long SET press -> -5 km/h
    self.assertAlmostEqual(self.CI.CS.out.cruiseState.speed, v_cruise - 5 * 0.27778, places=2)

  def test_resume_button_adjusts_up(self):
    self._step()
    self._press()  # engage with SET
    v_cruise = self.CI.CS.out.cruiseState.speed

    self.res_pressed = 1
    self._step()
    self.res_pressed = 0
    self._step()
    self.assertAlmostEqual(self.CI.CS.out.cruiseState.speed, v_cruise + 1 * 0.27778, places=2)

  def test_does_not_adjust_on_the_engaging_press(self):
    self._step()
    self._press(frames=leaf_long.LeafLongState.LONG_PRESS_FRAMES + 5)
    # the press that engaged must not also change the set speed
    self.assertAlmostEqual(self.CI.CS.out.cruiseState.speed, 36 * 0.27778, places=2)

  def test_cancel_disengages(self):
    self._step()
    self._press()
    self.assertTrue(self.CI.CS.out.cruiseState.enabled)
    self._step(structs.CarControl(cruiseControl={"cancel": True}))
    self._step()
    self.assertFalse(self.CI.CS.out.cruiseState.enabled)

  def test_adas_takeover_failure_faults(self):
    leaf_long.set_adas_disabled(False)
    self._step()
    self.assertTrue(self.CI.CS.out.accFaulted)
    self.assertFalse(self.CI.CS.out.cruiseState.enabled)

  def test_emits_adas_frames(self):
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = 0.5
    cc.actuators.longControlState = LongCtrlState.pid
    can_sends = self._step(cc)

    sent = {(m[0], m[2]): m[1] for m in can_sends}
    for key in ((0x2b0, leaf_long.CHASSIS_BUS), (0x1c3, leaf_long.CHASSIS_BUS),
                (0x30f, leaf_long.V_CAN_BUS), (0x2b1, leaf_long.V_CAN_BUS),
                (0x4cc, leaf_long.V_CAN_BUS), (0x239, leaf_long.CHASSIS_BUS),
                (0x180, leaf_long.CHASSIS_BUS), (0x75D, leaf_long.ADAS_TESTER_PRESENT_BUS)):
      self.assertTrue(key in sent, key)

    cruise_state = sent[(0x30f, leaf_long.V_CAN_BUS)]
    self.assertEqual(len(cruise_state), 3)
    self.assertEqual(cruise_state[2], nissan_checksum(cruise_state[:2]))

    accel = sent[(0x2b0, leaf_long.CHASSIS_BUS)]
    t = (accel[2] << 4) | (accel[1] & 0xF)
    self.assertEqual(t, leaf_long.accel_to_t(0.5))
    self.assertTrue(accel[4] & 0x40)

    brake = sent[(0x1c3, leaf_long.CHASSIS_BUS)]
    self.assertEqual(brake[7], (0x01 + 0xC3 + sum(brake[:7])) & 0xFF)
    self.assertEqual(((brake[0] & 0x3F) << 4) | (brake[1] >> 4), 0)

  def test_friction_brake_and_standstill_hold(self):
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = -1.5
    cc.actuators.longControlState = LongCtrlState.pid
    can_sends = self._step(cc)
    sent = {m[0]: m[1] for m in can_sends if m[2] == leaf_long.CHASSIS_BUS}
    self.assertEqual((sent[0x2b0][2] << 4) | (sent[0x2b0][1] & 0xF), leaf_long.PROPILOT_BRAKE_T)
    self.assertGreater(((sent[0x1c3][0] & 0x3F) << 4) | (sent[0x1c3][1] >> 4), 0)

    # stopped and holding: ramp the pressure to the ceiling, then hand over
    self.v_ego = 0.0
    cc.actuators.accel = -2.0
    cc.actuators.longControlState = LongCtrlState.stopping
    for _ in range(int(4.0 / DT_CTRL)):
      can_sends = self._step(cc)
    sent = {m[0]: m[1] for m in can_sends if m[2] == leaf_long.CHASSIS_BUS}
    self.assertFalse(any(m[0] == 0x1C3 and (((m[1][0] & 0x3F) << 4) | (m[1][1] >> 4)) > 0
                         for m in can_sends if m[2] == leaf_long.CHASSIS_BUS))
    self.assertEqual((sent[0x2b0][2] << 4) | (sent[0x2b0][1] & 0xF), leaf_long.PROPILOT_INACTIVE_T)

  def test_no_emulation_when_alpha_long_disabled(self):
    leaf_long.set_adas_disabled(True)
    CI = _make_interface(alpha_long=False)
    CI.update([(0, self._msgs())])
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    _, can_sends = CI.apply(cc.as_reader(), structs.CarControlSP(), 0)
    self.assertFalse(any(m[0] in (0x2b0, 0x1c3, 0x30f) for m in can_sends))


if __name__ == "__main__":
  unittest.main()
