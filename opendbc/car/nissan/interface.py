from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.nissan.carcontroller import CarController
from opendbc.car.nissan.carstate import CarState
from opendbc.car.nissan.values import CAR, NissanSafetyFlags
from opendbc.sunnypilot.car.nissan import leaf_long
from opendbc.sunnypilot.car.nissan.values import NissanSafetyFlagsSP

class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  DRIVABLE_GEARS = (structs.CarState.GearShifter.brake, structs.CarState.GearShifter.low)

  @staticmethod
  def get_pid_accel_limits(CP, CP_SP, current_speed, cruise_speed):
    if CP.openpilotLongitudinalControl:
      return leaf_long.ACCEL_MIN, leaf_long.ACCEL_MAX
    return CarInterfaceBase.get_pid_accel_limits(CP, CP_SP, current_speed, cruise_speed)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "nissan"
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.nissan)]
    ret.autoResumeSng = False
    ret.steerAtStandstill = True

    ret.steerLimitTimer = 1.0

    ret.steerActuatorDelay = 0.1

    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.radarUnavailable = True

    # Leaf alpha longitudinal: silence the ADAS unit and emulate its ACC/ProPILOT.
    # The stock system cannot drive the car any more once it is silenced, so this
    # is offered as an alpha feature only.
    ret.alphaLongitudinalAvailable = candidate in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC)
    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable
    # pcmCruise stays True: CarState emulates the cruise state openpilot used to
    # read from the ADAS, so engagement still comes from the wheel buttons.
    if ret.openpilotLongitudinalControl:
      ret.stopAccel = -2.0
      ret.longitudinalActuatorDelay = 0.3

    if candidate == CAR.NISSAN_ALTIMA:
      # Altima has EPS on C-CAN unlike the others that have it on V-CAN
      ret.safetyConfigs[0].safetyParam |= NissanSafetyFlags.ALT_EPS_BUS.value

    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    if candidate in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC):
      ret.safetyParam |= NissanSafetyFlagsSP.LEAF
      if stock_cp.openpilotLongitudinalControl:
        ret.safetyParam |= NissanSafetyFlagsSP.LEAF_LONG

    ret.intelligentCruiseButtonManagementAvailable = candidate != CAR.NISSAN_ALTIMA

    return ret

  def update(self, can_packets):
    ret, ret_sp = CarInterfaceBase.update(self, can_packets)

    if self.CP.openpilotLongitudinalControl:
      # The ADAS unit is the only transmitter on its own V-CAN segment, so silencing it
      # leaves that bus legitimately dead: it must not count as a missing or invalid bus.
      live_buses = [cp for bus, cp in self.can_parsers.items() if bus != Bus.adas]
      ret.canValid = all(cp.can_valid for cp in live_buses)
      ret.canTimeout = any(cp.bus_timeout for cp in live_buses)

    return ret, ret_sp

  @staticmethod
  def init(CP, CP_SP, can_recv, can_send):
    # The ADAS takeover (silencing) is driven from the controller, not here: it must
    # happen only once the harness relay has switched to car safety mode, and the
    # ADAS' V-CAN traffic must be emulated from the same moment so the car never sees
    # it go quiet (it latches an ACC inhibit if it does). See leaf_long / carcontroller.
    pass

  @staticmethod
  def deinit(CP, can_recv, can_send):
    if CP.openpilotLongitudinalControl:
      leaf_long.deinit_adas(can_recv, can_send)
