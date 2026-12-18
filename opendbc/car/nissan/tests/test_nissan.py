import time
import unittest

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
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
    self.car_accel = 0.0
    self.wheels_zero = False
    self.available = True
    self.set_pressed = 0
    self.res_pressed = 0
    self.propilot_pressed = 0
    self.gas = 0

  def tearDown(self):
    leaf_long.set_adas_disabled(None)

  def _msgs(self):
    speed_kph = 0.0 if self.wheels_zero else self.v_ego * 3.6
    msgs = [
      self.packer.make_can_msg("WHEEL_SPEEDS_REAR", 0, {"WHEEL_SPEED_RR": speed_kph, "WHEEL_SPEED_RL": speed_kph}),
      self.packer.make_can_msg("WHEEL_SPEEDS_FRONT", 0, {"WHEEL_SPEED_FR": speed_kph, "WHEEL_SPEED_FL": speed_kph}),
      self.packer.make_can_msg("STEER_TORQUE_SENSOR", 0, {"STEER_ANGLE": 0., "STEER_TORQUE_DRIVER": 0.}),
      self.packer.make_can_msg("GEARBOX", 0, {"GEAR_SHIFTER": 4}),  # D
      self.packer.make_can_msg("HUD_SETTINGS", 0, {"SPEED_MPH": 0}),
      self.packer.make_can_msg("ESP", 0, {"ESP_DISABLED": 0}),
      self.packer.make_can_msg("PROPULSION_FEEDBACK", 0, {"D": 0.}),
      self.packer.make_can_msg("ACCEL", 0, {"ROUGH_ACCEL": self.car_accel}),
      self.packer.make_can_msg("CRUISE_THROTTLE", 0, {
        "GAS_PEDAL": self.gas, "GAS_PEDAL_INVERTED": 255, "USER_BRAKE_PRESSED": 0,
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

  def _settle(self, cc):
    """Step until the panda has seen our engaged CRUISE_STATE, which unlocks actuation."""
    for _ in range(leaf_long.CRUISE_STATE_DIV + 1):
      self._step(cc)

  def _press(self, frames=5):
    """Hold SET for `frames` 100 Hz ticks."""
    for _ in range(frames):
      self.set_pressed = 1
      self._step()
    self.set_pressed = 0
    self._step()

  def test_cruise_available_follows_car_bit(self):
    # ProPILOT availability is the car's own CRUISE_AVAILABLE bit; the VCM toggles it from
    # the ProPILOT button. Pressing the button alone must not make us claim availability,
    # otherwise openpilot engages lateral before the panda sees acc_main go high.
    self.available = False
    self._step()
    self.assertFalse(self.CI.CS.out.cruiseState.available)

    self.propilot_pressed = 1
    self._step()
    self.propilot_pressed = 0
    self._step()
    self.assertFalse(self.CI.CS.out.cruiseState.available)

    self.available = True
    self._step()
    self.assertTrue(self.CI.CS.out.cruiseState.available)

    self.available = False
    self._step()
    self.assertFalse(self.CI.CS.out.cruiseState.available)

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

  def test_set_speed_uses_full_field_range(self):
    # The set speed uses the whole PROPILOT_HUD.SET_SPEED range, not the stock 30 km/h floor,
    # so engaging below 30 km/h sets the actual road speed instead of clamping up to 30.
    self.v_ego = 6.0  # 21.6 km/h
    self._step()
    self._press()
    self.assertTrue(self.CI.CS.out.cruiseState.enabled)
    self.assertAlmostEqual(self.CI.CS.out.cruiseState.speed, self.v_ego, places=2)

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
    self._step()
    self._press()  # engage: active long requests require the emulated cruise state on
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = 0.5
    cc.actuators.longControlState = LongCtrlState.pid
    # Collect a full period so the slower periodic frames (tester present is 2 s) are seen.
    sent = {}
    for _ in range(int(leaf_long.ADAS_TESTER_PRESENT_INTERVAL_S / DT_CTRL) + 20):
      for m in self._step(cc):
        sent[(m[0], m[2])] = m[1]

    for key in ((0x2b0, leaf_long.CHASSIS_BUS), (0x1c3, leaf_long.CHASSIS_BUS),
                (0x30f, leaf_long.V_CAN_BUS), (0x2b1, leaf_long.V_CAN_BUS),
                (0x4cc, leaf_long.V_CAN_BUS), (0x239, leaf_long.CHASSIS_BUS),
                (0x180, leaf_long.CHASSIS_BUS), (0x28f, leaf_long.CHASSIS_BUS),
                (0x75D, leaf_long.ADAS_TESTER_PRESENT_BUS)):
      self.assertTrue(key in sent, key)

    # the CCM only acts on our requests once the ADAS status says ACC is engaged
    status = sent[(0x28f, leaf_long.CHASSIS_BUS)]
    self.assertEqual(len(status), 5)
    self.assertEqual(status[0], 0)
    self.assertEqual(status[1], 0)
    self.assertTrue(status[4] & 0x80)                 # always set in the stock frames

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

  def test_max_accel_request_derates_with_speed(self):
    # Stock's lowest T request rises with speed; pinning T at the T_BP floor (2175) while
    # driving at speed makes the car drop ACC and latch its fault, so cap with speed.
    self.assertEqual(leaf_long.clip_accel(leaf_long.ACCEL_MAX, 0.0), leaf_long.ACCEL_MAX)
    self.assertEqual(leaf_long.clip_accel(-2.0, 10.0), -2.0)
    self.assertLess(leaf_long.clip_accel(leaf_long.ACCEL_MAX, 10.0), leaf_long.ACCEL_MAX)
    self.assertGreater(leaf_long.min_t_for_speed(10.0), leaf_long.T_BP[-1])

    self._step()
    self._press()
    cc = structs.CarControl()
    cc.enabled = True
    cc.longActive = True
    cc.actuators.accel = leaf_long.ACCEL_MAX
    cc.actuators.longControlState = LongCtrlState.pid
    self._settle(cc)

    def t_of(sends):
      dat = {(m[0], m[2]): m[1] for m in sends}[(0x2b0, leaf_long.CHASSIS_BUS)]
      return (dat[2] << 4) | (dat[1] & 0xF)

    self.v_ego = 2.0  # full request available below the envelope knee
    self.assertEqual(t_of(self._step(cc)), leaf_long.accel_to_t(leaf_long.ACCEL_MAX))

    self.v_ego = 10.0
    t = t_of(self._step(cc))
    self.assertGreater(t, leaf_long.accel_to_t(leaf_long.ACCEL_MAX))
    self.assertEqual(t, leaf_long.accel_to_t(leaf_long.clip_accel(leaf_long.ACCEL_MAX, self.v_ego)))
    self.assertGreaterEqual(t, int(round(leaf_long.min_t_for_speed(self.v_ego))))

    self.CI.update([(self.now, self._msgs())])
    new_actuators, _ = self.CI.apply(cc.as_reader(), structs.CarControlSP(), self.now)
    self.now += int(DT_CTRL * 1e9)
    self.assertAlmostEqual(new_actuators.accel, leaf_long.clip_accel(leaf_long.ACCEL_MAX, self.v_ego))

  def test_propulsion_aux_field_matches_stock(self):
    # 0x2B0 d7 is a 2-bit value protected by its complement in the upper two bits. Stock
    # pins it to 0 while the request idles and to 2 while it asks for the friction brake,
    # and rolls it every frame while it is actually driving. A frozen value is not stock.
    self._step()
    self._press()

    cc = structs.CarControl()
    cc.enabled = True
    cc.longActive = True
    cc.actuators.longControlState = LongCtrlState.pid
    self._settle(cc)

    def aux_of(sends):
      dat = {(m[0], m[2]): m[1] for m in sends}[(0x2b0, leaf_long.CHASSIS_BUS)]
      self.assertEqual((dat[7] >> 2) ^ (dat[7] & 0x3), 0x3)  # value + complement
      return dat[7]

    cc.actuators.accel = 0.5
    rolling = [aux_of(self._step(cc)) for _ in range(8)]
    self.assertGreater(len(set(rolling)), 1, "aux must roll while driving")

    cc.actuators.accel = -2.0  # friction brake
    self.assertEqual(aux_of(self._step(cc)), leaf_long.AUX_BRAKE << 2 | (~leaf_long.AUX_BRAKE & 0x3))

    self.gas = 255  # idle request during an override
    self.assertEqual(aux_of(self._step(cc)), leaf_long.AUX_IDLE << 2 | (~leaf_long.AUX_IDLE & 0x3))

  def test_long_request_respects_actuation_gate(self):
    # The panda allows a non-neutral 0x2B0 only while controls_allowed and the driver is
    # off the gas (get_longitudinal_allowed). Mirror that in Python so we never send a
    # request it will reject: gas press neutralises the request at once (but keeps the ACC
    # engaged bit, like stock), one extra neutral frame after release for gas_pressed_prev,
    # then resume.
    self._step()
    self._press()  # engage at 36 km/h

    cc = structs.CarControl()
    cc.enabled = True
    cc.longActive = True
    cc.actuators.accel = 0.5
    cc.actuators.longControlState = LongCtrlState.pid
    self._settle(cc)

    def accel_t(sends):
      dat = {(m[0], m[2]): m[1] for m in sends}[(0x2b0, leaf_long.CHASSIS_BUS)]
      return (dat[2] << 4) | (dat[1] & 0xF), dat

    t, _ = accel_t(self._step(cc))
    self.assertNotEqual(t, leaf_long.PROPILOT_INACTIVE_T)

    self.gas = 255
    t, dat = accel_t(self._step(cc))
    self.assertEqual(t, leaf_long.PROPILOT_INACTIVE_T)
    self.assertTrue(dat[4] & 0x40)  # ACC engaged bit stays set through the override

    self.gas = 0
    t, dat = accel_t(self._step(cc))
    self.assertEqual(t, leaf_long.PROPILOT_INACTIVE_T)  # gas_pressed_prev lag frame
    self.assertTrue(dat[4] & 0x40)

    t, dat = accel_t(self._step(cc))
    self.assertNotEqual(t, leaf_long.PROPILOT_INACTIVE_T)
    self.assertTrue(dat[4] & 0x40)

  def test_no_actuation_before_the_panda_sees_engagement(self):
    # The panda enters longitudinal controls on the engaged CRUISE_STATE we send, and only
    # then accepts a non-neutral 0x2B0. Wait for that frame instead of a fixed timer, and
    # start actuating the moment it has gone out.
    self._step()
    self._press()

    cc = structs.CarControl()
    cc.enabled = True
    cc.longActive = True
    cc.actuators.accel = 0.5
    cc.actuators.longControlState = LongCtrlState.pid

    engaged_frame_seen = False
    actuated = False
    for _ in range(leaf_long.CRUISE_STATE_DIV):
      sent = {(m[0], m[2]): m[1] for m in self._step(cc)}
      cruise_state = sent.get((0x30f, leaf_long.V_CAN_BUS))
      if cruise_state is not None and cruise_state[0] & 0x08:  # CRUISE_ENABLED
        engaged_frame_seen = True
      dat = sent[(0x2b0, leaf_long.CHASSIS_BUS)]
      if ((dat[2] << 4) | (dat[1] & 0xF)) != leaf_long.PROPILOT_INACTIVE_T:
        self.assertTrue(engaged_frame_seen, "requested before the panda saw the engagement")
        actuated = True

    self.assertTrue(actuated, "never actuated after the engaged CRUISE_STATE went out")

  def test_adas_state_byte_uses_stock_values_only(self):
    # 0x2B0 STATE is 0x80 with the brake released and 0x40 with it pressed (bits 7:6), plus
    # CRUISE_AVAILABLE in bit 5, so only 0x8C/0xAC/0x4C/0x6C ever go out. The car answers any
    # other value by dropping cruise availability (0x239 unsure1 = 40) and, while engaged,
    # latching its fault state (unsure1 = 46), which is what killed ACC.
    for brake in (0, 1):
      for available in (0, 1):
        state = leaf_long.adas_state_byte({"USER_BRAKE_PRESSED": brake, "CRUISE_AVAILABLE": available})
        self.assertIn(state, (0x4C, 0x6C, 0x8C, 0xAC))
        self.assertEqual(bool(state & 0x40), bool(brake))
        self.assertEqual(bool(state & 0x20), bool(available))

    # the car's brake bit is the only thing that moves bits 7:6; its counter toggles must not
    for unknown_b4_6 in (0, 1):
      self.assertEqual(leaf_long.adas_state_byte({"USER_BRAKE_PRESSED": 0, "CRUISE_AVAILABLE": 1,
                                                  "unknown_b4_6": unknown_b4_6}), 0xAC)

  def test_cruise_throttle_forward_strips_car_state_bits(self):
    # 0x239 b4 on the chassis bus keeps only the driver-brake bit + the ADAS counter.
    # The car's ACC-inhibit bit (b4 bit 7) must never be forwarded onto the CCM bus.
    cruise_throttle = {
      "USER_BRAKE_PRESSED": 1,
      "unknown_b4_2": 1, "unknown_b4_3": 1, "unknown_b4_4": 1,
      "unknown_b4_6": 1, "unknown_b4_7": 1,
    }
    msg = leaf_long.create_cruise_throttle_msg(self.packer, cruise_throttle, counter=2)
    self.assertEqual(msg[1][4], (1 << 5) | 2)

  def test_session_request_is_opened_on_the_adas_bus(self):
    msg = leaf_long.create_session_request()
    self.assertEqual((msg.address, msg.src), (leaf_long.ADAS_ECU_ADDR, leaf_long.ADAS_TESTER_PRESENT_BUS))
    self.assertEqual(bytes(msg.dat), bytes([0x02, 0x10, 0x85, 0, 0, 0, 0, 0]))

  def test_takeover_emulates_v_can_before_silencing_the_adas(self):
    # During the takeover the ADAS' V-CAN traffic must be emulated so the car never
    # sees it go quiet (it latches an ACC inhibit if it does), but the chassis long
    # frames must wait until the ADAS is actually silenced.
    leaf_long.set_adas_disabled(None)
    self.CI = _make_interface()
    can_sends = self._step()
    addrs = {m[0] for m in can_sends}
    self.assertIn(0x108, addrs)
    self.assertIn(0x30F, addrs)
    self.assertNotIn(0x2B0, addrs)
    self.assertNotIn(0x1C3, addrs)

  def test_takeover_keeps_chassis_alive_once_silencing_starts(self):
    # The VCM watches the ADAS on Chassis CAN 2 and latches the inhibit ~0.25 s after
    # it goes quiet, so neutral chassis frames must be emitted as soon as we start
    # silencing - not only after the silence is confirmed.
    leaf_long.set_adas_disabled(None)
    self.CI = _make_interface()
    self._step()  # starts the takeover timer
    self.CI.CC.leaf_takeover_start -= leaf_long.TAKEOVER_WARMUP_S + 0.1
    can_sends = []
    for _ in range(4):  # cover the divided status/heartbeat emission
      can_sends += self._step()

    sent = {(m[0], m[2]): m[1] for m in can_sends}
    for key in ((0x2b0, leaf_long.CHASSIS_BUS), (0x1c3, leaf_long.CHASSIS_BUS),
                (0x28f, leaf_long.CHASSIS_BUS)):
      self.assertIn(key, sent)
    # not engaged yet -> only the neutral idle request goes out
    accel = sent[(0x2b0, leaf_long.CHASSIS_BUS)]
    self.assertEqual((accel[2] << 4) | (accel[1] & 0xF), leaf_long.PROPILOT_INACTIVE_T)
    self.assertFalse(accel[4] & 0x40)

  def test_adas_status_tracks_long_engaged_bit(self):
    # Stock keeps ADAS_STATUS.ACC_ENGAGED equal to the 0x2B0 engaged flag, and the CCM only
    # acts on 0x2B0/0x1C3 while it is set. Keep them in lockstep rather than tying it to
    # cruiseState.enabled (which stays 1 through a gas override while 0x2B0 goes neutral).
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = 0.0
    cc.actuators.longControlState = LongCtrlState.pid

    def status():
      for _ in range(leaf_long.ADAS_STATUS_DIV):
        sent = {m[0]: m[1] for m in self._step(cc) if m[2] == leaf_long.CHASSIS_BUS}
        if 0x28f in sent:
          return sent[0x28f], sent[0x2b0]
      raise AssertionError("ADAS_STATUS not sent")

    dat, accel = status()
    self.assertFalse(dat[2] & 0x40)   # ACC_ENGAGED
    self.assertFalse(accel[4] & 0x40)  # 0x2B0 engaged

    self._press()  # SET engages the emulated cruise
    self._settle(cc)
    dat, accel = status()
    self.assertTrue(dat[2] & 0x40)
    self.assertTrue(accel[4] & 0x40)
    self.assertTrue(dat[3] & 0x10)   # AVAILABLE

  def test_adas_heartbeat(self):
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = 0.0
    cc.actuators.longControlState = LongCtrlState.pid
    seen = []
    for _ in range(leaf_long.ADAS_HEARTBEAT_DIV * 2):
      for m in self._step(cc):
        if m[0] == 0x21e and m[2] == leaf_long.CHASSIS_BUS:
          seen.append(m[1])
    self.assertEqual(len(seen), 2)
    for dat in seen:
      self.assertEqual(len(dat), 8)
      self.assertEqual(dat[:6], bytes(6))
      self.assertEqual(dat[7], 0x20 | dat[6])
      self.assertLessEqual(dat[6], 3)

  def test_adas_message_set(self):
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = 0.0
    cc.actuators.longControlState = LongCtrlState.pid
    seen = {0x108: 0, 0x27a: 0, 0x3d0: 0, 0x4cb: 0, 0x4ed: 0, 0x53e: 0,
            0x21e: 0}
    frames = leaf_long.ADAS_HEARTBEAT_DIV * 10
    for _ in range(frames):
      for addr, _dat, _bus in self._step(cc):
        if addr in seen:
          seen[addr] += 1
    self.assertEqual(seen[0x108], frames)
    self.assertEqual(seen[0x27a], frames // 2)
    self.assertEqual(seen[0x3d0], frames // 2)
    for addr in (0x4cb, 0x4ed, 0x53e):          # 10 Hz
      self.assertEqual(seen[addr], frames // leaf_long.V_CAN_10HZ_DIV, hex(addr))
    self.assertEqual(seen[0x21e], frames // leaf_long.ADAS_HEARTBEAT_DIV)  # 12.5 Hz

  def test_low_speed_braking_uses_friction(self):
    # Regen fades out at walking pace, so a braking request there has to be answered with
    # real friction pressure. In drive 10 a -0.8 m/s^2 request at 4.7 kph went out as 29
    # counts, which was not enough to stop the car and it crept.
    self.assertLess(leaf_long.accel_to_brake_pressure(-0.8, 11.0), 60)    # ~40 kph: regen
    self.assertGreater(leaf_long.accel_to_brake_pressure(-0.8, 1.3), 150)  # ~5 kph: friction
    self.assertEqual(leaf_long.regen_accel_limit(0.0), 0.0)
    self.assertAlmostEqual(leaf_long.regen_accel_limit(20.0), leaf_long.PROPILOT_ACCEL_MIN)

    self._step()
    self._press()
    cc = structs.CarControl()
    cc.enabled = True
    cc.longActive = True
    cc.actuators.accel = -0.8
    cc.actuators.longControlState = LongCtrlState.pid
    self._settle(cc)

    self.v_ego = 1.3  # ~4.7 kph
    sent = {m[0]: m[1] for m in self._step(cc) if m[2] == leaf_long.CHASSIS_BUS}
    self.assertEqual((sent[0x2b0][2] << 4) | (sent[0x2b0][1] & 0xF), leaf_long.PROPILOT_BRAKE_T)
    self.assertGreater(((sent[0x1c3][0] & 0x3F) << 4) | (sent[0x1c3][1] >> 4), 150)

  def test_friction_brake_and_standstill_hold(self):
    self._step()
    self._press()  # engage: active long requests require the emulated cruise state on
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = -1.5
    cc.actuators.longControlState = LongCtrlState.pid
    self._settle(cc)
    can_sends = self._step(cc)
    sent = {m[0]: m[1] for m in can_sends if m[2] == leaf_long.CHASSIS_BUS}
    self.assertEqual((sent[0x2b0][2] << 4) | (sent[0x2b0][1] & 0xF), leaf_long.PROPILOT_BRAKE_T)
    self.assertGreater(((sent[0x1c3][0] & 0x3F) << 4) | (sent[0x1c3][1] >> 4), 0)

    # stopped and holding: stay in the normal driving request, with the friction pressure
    # tracking the stopping decel and the request still engaged
    self.v_ego = 0.0
    cc.actuators.accel = -2.0
    cc.actuators.longControlState = LongCtrlState.stopping
    for _ in range(int(4.0 / DT_CTRL)):
      can_sends = self._step(cc)
    sent = {m[0]: m[1] for m in can_sends if m[2] == leaf_long.CHASSIS_BUS}
    held_pressure = ((sent[0x1c3][0] & 0x3F) << 4) | (sent[0x1c3][1] >> 4)
    self.assertGreater(held_pressure, 0)
    self.assertTrue(sent[0x1c3][5] & 0x80)  # friction brake still asserted while holding
    self.assertEqual((sent[0x2b0][2] << 4) | (sent[0x2b0][1] & 0xF), leaf_long.PROPILOT_BRAKE_T)
    self.assertTrue(sent[0x2b0][4] & 0x40)  # still engaged, same as when driving

  def _hold_at_standstill(self):
    self._step()
    self._press()  # engage: active long requests require the emulated cruise state on
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = -2.0
    cc.actuators.longControlState = LongCtrlState.stopping
    self._settle(cc)
    self.v_ego = 0.0
    for _ in range(int(4.0 / DT_CTRL)):
      self._step(cc)
    return cc

  def test_cruise_state_never_announces_standstill_or_resume(self):
    # The standstill/resume handshake bits are what the faulting drives had in common, so they
    # are left at zero and the friction brake holds the car at the stop instead.
    hold_cc = self._hold_at_standstill()

    for _ in range(leaf_long.CRUISE_STATE_DIV):
      cruise_state = {(m[0], m[2]): m[1] for m in self._step(hold_cc)}.get((0x30f, leaf_long.V_CAN_BUS))
      if cruise_state is not None:
        self.assertEqual(cruise_state[0], 0x08)  # enabled only

    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = 0.5
    cc.actuators.longControlState = LongCtrlState.pid

    for _ in range(leaf_long.CRUISE_STATE_DIV):
      sent = {(m[0], m[2]): m[1] for m in self._step(cc)}
      cruise_state = sent.get((0x30f, leaf_long.V_CAN_BUS))
      if cruise_state is not None:
        self.assertEqual(cruise_state[0], 0x08)
      # and the request acts again straight away, with no handshake in between
      accel = sent[(0x2b0, leaf_long.CHASSIS_BUS)]
      self.assertNotEqual((accel[2] << 4) | (accel[1] & 0xF), leaf_long.PROPILOT_INACTIVE_T)
      self.assertTrue(accel[4] & 0x40)

  def test_friction_brake_tracks_request_while_stopping(self):
    # The stop must track the requested deceleration rather than ramping to the pressure
    # ceiling, which made the last metres of a stop abrupt.
    self._step()
    self._press()
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = -0.5
    cc.actuators.longControlState = LongCtrlState.stopping
    self._settle(cc)

    self.v_ego = 0.4
    sent = {(m[0], m[2]): m[1] for m in self._step(cc)}
    pressure = ((sent[(0x1c3, leaf_long.CHASSIS_BUS)][0] & 0x3F) << 4) | (sent[(0x1c3, leaf_long.CHASSIS_BUS)][1] >> 4)
    self.assertLess(pressure, leaf_long.BRAKE_PRESSURE_MAX // 2)
    self.assertTrue(sent[(0x2b0, leaf_long.CHASSIS_BUS)][4] & 0x40)

  def test_standstill_keeps_normal_driving_request(self):
    # There is no separate standstill state: at a stop the controller keeps sending the same
    # active driving request, with the friction pressure tracking the stopping decel.
    self._step()
    self._press()
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = -2.0
    cc.actuators.longControlState = LongCtrlState.stopping
    self._settle(cc)
    self.v_ego = 0.0
    for _ in range(int(2.0 / DT_CTRL)):
      self._step(cc)

    pressures = []
    for _ in range(60):
      sent = {(m[0], m[2]): m[1] for m in self._step(cc)}
      accel = sent[(0x2b0, leaf_long.CHASSIS_BUS)]
      brake = sent[(0x1c3, leaf_long.CHASSIS_BUS)]
      self.assertEqual((accel[2] << 4) | (accel[1] & 0xF), leaf_long.PROPILOT_BRAKE_T)
      self.assertTrue(accel[4] & 0x40)  # propulsion stays engaged while holding
      if (0x28f, leaf_long.CHASSIS_BUS) in sent:
        self.assertTrue(sent[(0x28f, leaf_long.CHASSIS_BUS)][2] & 0x40)  # ACC_ENGAGED
      pressures.append(((brake[0] & 0x3F) << 4) | (brake[1] >> 4))
      self.assertTrue(brake[5] & 0x80)  # friction brake stays asserted for the whole hold

    self.assertGreater(min(pressures), 0)
    self.assertEqual(len(set(pressures)), 1)  # steady, no standstill ramp/handover

    # resuming acts on the request straight away with no state transition in between
    cc.actuators.accel = 0.5
    cc.actuators.longControlState = LongCtrlState.pid
    sent = {(m[0], m[2]): m[1] for m in self._step(cc)}
    accel = sent[(0x2b0, leaf_long.CHASSIS_BUS)]
    self.assertNotEqual((accel[2] << 4) | (accel[1] & 0xF), leaf_long.PROPILOT_BRAKE_T)
    self.assertTrue(accel[4] & 0x40)
    brake = sent[(0x1c3, leaf_long.CHASSIS_BUS)]
    self.assertEqual(((brake[0] & 0x3F) << 4) | (brake[1] >> 4), 0)

  def test_creep_compensation_adds_pressure_at_walking_pace(self):
    p_stop = leaf_long.accel_to_brake_pressure(-0.4, 0.0)
    p_fast = leaf_long.accel_to_brake_pressure(-0.4, leaf_long.CREEP_V_MAX)
    self.assertAlmostEqual(p_stop, round((0.4 + leaf_long.CREEP_ACCEL) * leaf_long.BRAKE_PRESSURE_GAIN), delta=1)
    self.assertGreater(p_stop, p_fast)  # creep has to be overcome by the friction brake
    self.assertEqual(leaf_long.creep_accel(leaf_long.CREEP_V_MAX), 0.0)
    self.assertGreaterEqual(leaf_long.creep_accel(0.0), leaf_long.CREEP_ACCEL)

  def test_stop_hold_releases_only_on_drive_request(self):
    # At a stop a zero/negative request must keep the friction brake applied; the Leaf's creep
    # would roll the car forward again. Only a real positive drive request releases the hold.
    self._step()
    self._press()
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = 0.0
    cc.actuators.longControlState = LongCtrlState.pid
    self._settle(cc)
    self.v_ego = 0.0
    for _ in range(int(2.0 / DT_CTRL)):
      sent = {(m[0], m[2]): m[1] for m in self._step(cc)}
    brake = sent[(0x1c3, leaf_long.CHASSIS_BUS)]
    held_pressure = ((brake[0] & 0x3F) << 4) | (brake[1] >> 4)
    self.assertTrue(self.CI.CC.leaf_holding)
    self.assertGreater(held_pressure, 0)

    cc.actuators.accel = 0.3
    sent = {(m[0], m[2]): m[1] for m in self._step(cc)}
    self.assertFalse(self.CI.CC.leaf_holding)
    brake = sent[(0x1c3, leaf_long.CHASSIS_BUS)]
    self.assertEqual(((brake[0] & 0x3F) << 4) | (brake[1] >> 4), 0)

  def test_braking_does_not_taper_off_near_stop(self):
    # The car used to ease the friction request off near zero speed, letting the creep function
    # hold it at a walking crawl. Keep the requested decel through the stop instead.
    self._step()
    self._press()
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = -0.4
    cc.actuators.longControlState = LongCtrlState.pid
    self._settle(cc)

    pressures = []
    for v in (1.2, 0.8, 0.4, 0.25):
      self.v_ego = v
      # let the speed filter settle so aEgo is not responding to the step change
      for _ in range(30):
        sent = {(m[0], m[2]): m[1] for m in self._step(cc)}
      brake = sent[(0x1c3, leaf_long.CHASSIS_BUS)]
      pressures.append(((brake[0] & 0x3F) << 4) | (brake[1] >> 4))

    self.assertTrue(all(p > 0 for p in pressures))
    # No ease-off at low speed; the creep compensation actually raises the request.
    self.assertGreaterEqual(pressures[-1], pressures[0])

  def _coast_to(self, v_target, decel=0.8):
    while self.v_ego > v_target:
      self.v_ego = max(v_target, self.v_ego - decel * DT_CTRL)
      self.car_accel = -decel
      self._step()

  def test_low_speed_speed_estimate_rides_through_wheel_cutoff(self):
    # Learn the accelerometer offset at speed, slow down to the wheel-speed cutoff, then let
    # the sensors snap to 0 while the car still decelerates at -0.5 m/s^2.
    self.v_ego = 2.0
    self.car_accel = 0.0
    for _ in range(100):
      self._step()
    self._coast_to(0.4)

    self.wheels_zero = True
    self.car_accel = -0.5
    saw_moving = False
    for _ in range(150):
      self.v_ego = max(0.0, self.v_ego - 0.5 * DT_CTRL)
      self._step()
      cs = self.CI.CS.out
      self.assertGreater(cs.vEgo, -0.1)
      # no wheel-cutoff deceleration spike in the speed filter
      self.assertGreater(cs.aEgo, -1.5)
      if cs.vEgo > 0.1:
        saw_moving = True
    self.assertTrue(saw_moving)  # the estimate kept rolling instead of snapping to 0
    self.assertTrue(self.CI.CS.out.standstill)
    self.assertLess(self.CI.CS.out.vEgo, 0.1)

  def test_wheel_cutoff_does_not_report_standstill_while_decelerating(self):
    self.v_ego = 2.0
    self.car_accel = 0.0
    for _ in range(100):
      self._step()
    self._coast_to(0.4)

    self.wheels_zero = True
    self.car_accel = -0.5
    self._step()
    cs = self.CI.CS.out
    self.assertFalse(cs.standstill)  # still moving ~0.4 m/s even though the wheels read 0
    self.assertGreater(cs.vEgo, 0.2)

  def test_low_speed_brake_trim_tracks_measured_decel(self):
    ctrl = self.CI.CC

    ctrl.leaf_brake_trim = 0.
    # requested 0.4 m/s^2, only 0.1 delivered -> add pressure
    self.assertGreater(ctrl._leaf_long_apply_trim(50, -0.4, 1.0, -0.1), 50)

    ctrl.leaf_brake_trim = 0.
    # a 2 m/s^2 lurch while 0.4 was requested -> cut pressure
    self.assertLess(ctrl._leaf_long_apply_trim(150, -0.4, 0.5, -2.0), 150)

    ctrl.leaf_brake_trim = 0.
    # above TRIM_V_MAX the open-loop model is used as-is
    self.assertEqual(ctrl._leaf_long_apply_trim(50, -0.4, 5.0, -0.1), 50)

  def test_brake_trim_ignores_wheel_speed_cutoff_spike(self):
    ctrl = self.CI.CC
    ctrl.leaf_brake_trim = 0.
    # below ~1 kph the wheel speeds snap to 0 and the speed filter reports a ~2 m/s^2
    # spike; the friction request must not collapse in response
    self.assertEqual(ctrl._leaf_long_apply_trim(70, -0.3, 0.2, -2.2), 70)
    ctrl.leaf_brake_trim = -30.
    self.assertEqual(ctrl._leaf_long_apply_trim(70, -0.3, 0.2, -2.2), 40)

  def test_stop_hold_is_smooth_and_bounded(self):
    self._step()
    self._press()
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    cc.actuators.accel = -0.4
    cc.actuators.longControlState = LongCtrlState.pid
    self._settle(cc)

    self.v_ego = 0.4
    self.car_accel = -0.5
    for _ in range(20):
      self._step(cc)

    # wheels drop to 0 and openpilot's stopping state ramps its hold request to -2 m/s^2
    self.v_ego = 0.0
    self.car_accel = -0.5
    cc.actuators.longControlState = LongCtrlState.stopping
    cc.actuators.accel = -2.0
    pressures = []
    for _ in range(int(3.0 / DT_CTRL)):
      sent = {(m[0], m[2]): m[1] for m in self._step(cc)}
      brake = sent[(0x1c3, leaf_long.CHASSIS_BUS)]
      pressures.append(((brake[0] & 0x3F) << 4) | (brake[1] >> 4))

    self.assertGreater(min(pressures), 0)  # never releases the brake at the stop
    self.assertLessEqual(max(pressures), int(round(leaf_long.HOLD_PRESSURE)))  # no brake slam
    self.assertEqual(pressures[-1], int(round(leaf_long.HOLD_PRESSURE)))
    max_step = max(abs(b - a) for a, b in zip(pressures[:-1], pressures[1:], strict=True))
    self.assertLessEqual(max_step, leaf_long.HOLD_PRESSURE_RAMP * DT_CTRL + 1)

  def test_silent_adas_bus_is_not_a_fault(self):
    # the ADAS unit is the only transmitter on its own V-CAN segment, so once it is
    # silenced that bus is dead by design and must not look like a broken harness
    for _ in range(70):
      self._step()

    self.assertTrue(self.CI.can_parsers[Bus.adas].bus_timeout)
    self.assertFalse(self.CI.can_parsers[Bus.adas].can_valid)
    self.assertFalse(self.CI.CS.out.canTimeout)
    live_buses = [cp for bus, cp in self.CI.can_parsers.items() if bus != Bus.adas]
    self.assertEqual(all(cp.can_valid for cp in live_buses), self.CI.CS.out.canValid)

  def test_eps_lkas_state_is_reported(self):
    # the EPS cancels (11) and then inhibits (14) LKAS; openpilot has to stop pretending
    def step_with_status(status):
      self._step()
      msg = self.packer.make_can_msg("STEER_TORQUE_SENSOR", 0, {"LKAS_STATUS": status})
      self.CI.update([(self.now, [msg])])
      return self.CI.CS.out

    for status, temporary, permanent in ((5, False, False), (6, False, False), (9, True, False),
                                         (11, False, False), (14, False, True)):
      cs = step_with_status(status)
      self.assertEqual(temporary, cs.steerFaultTemporary, status)
      self.assertEqual(permanent, cs.steerFaultPermanent, status)

  def test_adas_resuming_hands_longitudinal_back(self):
    self._step()
    self._press()
    self.assertTrue(self.CI.CS.out.cruiseState.enabled)

    adas_msg = self.packer.make_can_msg("CRUISE_STATE", 2, {"CRUISE_ENABLED": 1, "COUNTER": 0, "CHECKSUM": 0})

    # a single frame is not enough: while the relay is still closed our own 0x30F is
    # received back on the ADAS segment
    self.CI.update([(self.now, [adas_msg])])
    self.assertIs(True, leaf_long.adas_disabled)
    self.assertFalse(self.CI.CS.out.accFaulted)

    # but sustained CRUISE_STATE means the unit itself is back
    time.sleep(leaf_long.ADAS_RESUME_CONFIRM_S + 0.1)
    self.CI.update([(self.now, [adas_msg])])
    self.assertIs(False, leaf_long.adas_disabled)
    self.assertTrue(self.CI.CS.out.accFaulted)
    cc = structs.CarControl()
    cc.enabled = True
    cc.latActive = True
    cc.longActive = True
    _, can_sends = self.CI.apply(cc.as_reader(), structs.CarControlSP(), self.now)
    self.assertFalse(any(m[0] in (0x2b0, 0x1c3, 0x30f) for m in can_sends))

  def test_dead_bus_is_still_a_fault_without_alpha_long(self):
    CI = _make_interface(alpha_long=False)
    for i in range(70):
      CI.update([(i * int(DT_CTRL * 1e9), self._msgs())])
    self.assertTrue(CI.CS.out.canTimeout)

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


class TestLeafLongAdasTakeover(unittest.TestCase):
  def tearDown(self):
    leaf_long.set_adas_disabled(None)

  def test_adas_silent(self):
    self.assertTrue(leaf_long.adas_silent(lambda wait_for_one=False: [], duration=0.01))
    # the car keeps talking on its own buses, that is not the ADAS
    car = [[CanData(0x239, bytes(8), 0), CanData(0x1c3, bytes(8), 1)]]
    self.assertTrue(leaf_long.adas_silent(lambda wait_for_one=False: car, duration=0.01))
    adas = [[CanData(0x30f, bytes(3), 2)]]
    self.assertFalse(leaf_long.adas_silent(lambda wait_for_one=False: adas, duration=0.01))

  def test_takeover_accepts_silence_without_a_response(self):
    # the unit answers only after it stopped transmitting: silence is the real signal
    sent = []
    ok = leaf_long.init_adas(lambda wait_for_one=False: [], lambda msgs: sent.append(msgs))
    self.assertTrue(ok)
    self.assertIs(True, leaf_long.adas_disabled)
    self.assertEqual(0x75d, sent[0][0].address)
    self.assertEqual(b"\x10\x85", sent[0][0].dat[1:3])

  def test_takeover_fails_when_the_adas_keeps_talking(self):
    ok = leaf_long.init_adas(lambda wait_for_one=False: [[CanData(0x30f, bytes(3), 2)]], lambda msgs: None)
    self.assertFalse(ok)
    self.assertIs(False, leaf_long.adas_disabled)


if __name__ == "__main__":
  unittest.main()
