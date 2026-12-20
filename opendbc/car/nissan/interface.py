from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.nissan.carcontroller import CarController
from opendbc.car.nissan.carstate import CarState
from opendbc.car.nissan.nissancan import LEAF_FEEDBACK_ADDR, LEAF_GW_HEARTBEAT, LEAF_LONG_BUS
from opendbc.car.nissan.values import CAR, CarControllerParams, NissanSafetyFlags
from opendbc.sunnypilot.car.nissan.values import NissanSafetyFlagsSP

class CarInterface(CarInterfaceBase):
  @staticmethod
  def get_pid_accel_limits(CP, CP_SP, current_speed, cruise_speed):
    if CP.carFingerprint in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC) and CP.openpilotLongitudinalControl:
      return CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX
    return CarInterfaceBase.get_pid_accel_limits(CP, CP_SP, current_speed, cruise_speed)

  CarState = CarState
  CarController = CarController

  DRIVABLE_GEARS = (structs.CarState.GearShifter.brake, structs.CarState.GearShifter.low)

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

    # Longitudinal via the inline leaf-gw Chassis CAN gateway (github.com/siigna/leaf-gw).
    # openpilot emits the real 0x2B0/0x1C3 on the gateway's control bus; the
    # gateway keeps the stock ADAS ECU live and preserves AEB by magnitude
    # arbitration. No ECU takeover in init() -- that is the whole point.
    # Offered only when the gateway's heartbeat is on its bus: without the gateway
    # the frames reach nothing and stock ProPILOT would really be driving.
    # It also needs 0x180, which the controller uses to check the car follows what it sent.
    ret.alphaLongitudinalAvailable = (candidate in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC) and
                                      LEAF_GW_HEARTBEAT in fingerprint[LEAF_LONG_BUS] and
                                      LEAF_FEEDBACK_ADDR in fingerprint[0 if candidate == CAR.NISSAN_LEAF else 1])
    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable
    # pcmCruise stays True: stock ProPILOT ICC engagement (0x30f) gates openpilot and panda; openpilot supplies accel

    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[0].safetyParam |= NissanSafetyFlags.LONG_CONTROL.value
      ret.stopAccel = -2.0

    if candidate == CAR.NISSAN_ALTIMA:
      # Altima has EPS on C-CAN unlike the others that have it on V-CAN
      ret.safetyConfigs[0].safetyParam |= NissanSafetyFlags.ALT_EPS_BUS.value

    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    if candidate in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC):
      ret.safetyParam |= NissanSafetyFlagsSP.LEAF

    # ICBM spoofs cruise buttons; never alongside openpilot longitudinal
    ret.intelligentCruiseButtonManagementAvailable = candidate != CAR.NISSAN_ALTIMA and not stock_cp.openpilotLongitudinalControl

    return ret
