import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.lateral import apply_std_steer_angle_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.nissan import nissancan
from opendbc.car.nissan.values import CAR, CarControllerParams
from opendbc.car.common.filter_simple import FirstOrderFilter

from opendbc.sunnypilot.car.nissan.icbm import IntelligentCruiseButtonManagementInterface

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState


class FollowMonitor:
  """One-sided check that the car follows what openpilot sent through leaf-gw.

  Faults when the car is slowing LESS than openpilot asked -- T sent LAG ago minus the
  T the car is acting on (0x180) above TOL -- for WINDOW seconds: the gateway isn't
  relaying, or the car isn't obeying. Slowing MORE than asked is fine: that's stock
  winning the arbitration. Latches until longitudinal goes inactive. Time-based, so it
  holds at any controller rate. On 37 stock Leafs a perfect relay never trips it
  (p99.9 residual 61, 0 of 127 segments)."""
  LAG = 0.16     # s
  TOL = 60       # T counts
  WINDOW = 1.0   # s

  def __init__(self):
    self.hist = []          # (time, T sent)
    self.bad_since = None
    self.fault = False

  def update(self, op_t, feedback, active, evaluate, now):
    if not active or now is None:   # no clock -> can't check; never crash the controller
      self.hist, self.bad_since, self.fault = [], None, False
      return False
    self.hist.append((now, op_t))
    while len(self.hist) > 1 and self.hist[1][0] <= now - self.LAG:
      self.hist.pop(0)
    t0, lagged = self.hist[0]
    if (not evaluate or feedback is None or t0 > now - self.LAG or
        any(t == CarControllerParams.PROPILOT_BRAKE_RAW for _, t in self.hist)):
      self.bad_since = None
      return self.fault
    if lagged - feedback > self.TOL:
      self.bad_since = now if self.bad_since is None else self.bad_since
      if now - self.bad_since >= self.WINDOW:
        self.fault = True
    else:
      self.bad_since = None
    return self.fault


class CarController(CarControllerBase, IntelligentCruiseButtonManagementInterface):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.car_fingerprint = CP.carFingerprint

    self.angle_filter = FirstOrderFilter(0.0, 0.1, DT_CTRL)

    self.apply_angle_last = 0

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.follow = FollowMonitor()

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel

    can_sends = []

    ### LONGITUDINAL ###
    # openpilot emits the real Leaf ADAS frames (0x2B0 propulsion/regen, 0x1C3
    # friction brake) on the leaf-gw control bus. It does NOT silence the stock
    # ADAS ECU, so stock AEB stays live; the inline gateway re-emits these onto
    # Chassis CAN and yields to a stronger stock request (magnitude arbitration).
    if self.CP.openpilotLongitudinalControl and self.car_fingerprint in (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC):
      accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
      stopping = actuators.longControlState == LongCtrlState.stopping
      brake_mode = CC.longActive and (accel < CarControllerParams.PROPILOT_ACCEL_MIN or stopping)

      if CC.longActive:
        if brake_mode:
          raw_accel = CarControllerParams.PROPILOT_BRAKE_RAW
        else:
          raw_accel = round(float(np.interp(accel, CarControllerParams.ACCEL_BP, CarControllerParams.T_BP)))
      else:
        raw_accel = CarControllerParams.PROPILOT_INACTIVE_RAW

      brake_pressure = round(max(0.0, CarControllerParams.PROPILOT_ACCEL_MIN - accel) * CarControllerParams.BRAKE_GAIN) if brake_mode else 0
      if stopping and CS.out.vEgo < CarControllerParams.V_EGO_STOPPING:
        brake_pressure = CarControllerParams.BRAKE_MAX
      brake_pressure = int(np.clip(brake_pressure, 0, CarControllerParams.BRAKE_MAX))

      can_sends.append(nissancan.create_accel_command(raw_accel, self.frame, CC.longActive))
      CS.gw_follow_fault = self.follow.update(raw_accel, CS.leaf_feedback, CC.longActive,
                                              CS.out.vEgo > 2.0 and not CS.out.gasPressed and not CS.out.brakePressed,
                                              None if now_nanos is None else now_nanos * 1e-9)
      can_sends.append(nissancan.create_brake_command(brake_pressure, self.frame,
                                                      CC.longActive and brake_pressure > 0, brake_mode))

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

    if self.CP.carFingerprint != CAR.NISSAN_ALTIMA and self.frame % 2 == 0:
      can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame, pcm_cancel_cmd))

    can_sends.append(nissancan.create_steering_control(
      self.packer, self.apply_angle_last, self.frame, CC.latActive, lkas_max_torque))

    # Below are the HUD messages. We copy the stock message and modify
    if self.CP.carFingerprint != CAR.NISSAN_ALTIMA:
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
      new_actuators.accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))

    self.frame += 1
    return new_actuators, can_sends
