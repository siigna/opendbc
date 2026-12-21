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
  """Leaf longitudinal via the leaf-gw gateway. openpilot TXes the real
  0x2B0 / 0x1C3 on the control bus (V-CAN); panda bounds them with the shared
  longitudinal helpers and gates on controls_allowed + gas-not-pressed."""

  TX_MSGS = [[0x169, 0], [0x2b1, 0], [0x4cc, 0], [0x239, 2], [0x2b0, 2], [0x1c3, 2]]

  # mirrors CarControllerParams / modes/nissan.h NISSAN_LONG_LIMITS
  GW_BUS = 2
  MAX_GAS = 3415
  MIN_GAS = 2272
  INACTIVE_GAS = 2595
  MAX_BRAKE = 659

  def setUp(self):
    self.packer = CANPackerSafety("nissan_leaf_2018_generated")
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(NissanSafetyFlagsSP.LEAF)
    self.safety.set_safety_hooks(CarParams.SafetyModel.nissan, NissanSafetyFlags.LONG_CONTROL)
    self.safety.init_tests()
    self._rx(self._heartbeat_msg())  # an inline gateway: without it nothing is allowed

  def _accel_msg(self, command, active=True):
    t = int(command)
    inverse = (~t) & 0xFFF
    dat = bytes([
      inverse & 0xFF,
      (((inverse >> 8) & 0xF) << 4) | (t & 0xF),
      (t >> 4) & 0xFF,
      0xAC, 0x5B if active else 0x1B, 0x00, 0x0E, 0x03,
    ])
    return make_msg(self.GW_BUS, 0x2b0, 8, dat)

  def _brake_msg(self, pressure, active=True, brake_mode=False):
    pressure = int(pressure)
    dat = bytearray(8)
    dat[0] = (pressure >> 4) & 0x3F
    dat[1] = (pressure & 0xF) << 4
    dat[4] = 0x64
    dat[5] = (0x80 if active else 0) | (0x04 if brake_mode else 0)
    dat[6] = 0xFF
    dat[7] = (0x01 + 0xC3 + sum(dat[:7])) & 0xFF
    return make_msg(self.GW_BUS, 0x1c3, 8, bytes(dat))

  def test_leaf_gas_limits(self):
    self.safety.set_controls_allowed(True)
    for cmd in range(0, 4096, 32):
      should_tx = self.MIN_GAS <= cmd <= self.MAX_GAS
      self.assertEqual(should_tx, self._tx(self._accel_msg(cmd)), msg=f"gas={cmd}")

  def test_leaf_brake_limits(self):
    self.safety.set_controls_allowed(True)
    for p in range(0, 1024, 16):
      should_tx = p <= self.MAX_BRAKE
      self.assertEqual(should_tx, self._tx(self._brake_msg(p, active=p > 0, brake_mode=p > 0)), msg=f"brake={p}")

  def test_leaf_disengaged_requires_inactive(self):
    self.safety.set_controls_allowed(False)
    # only the inactive no-op may go out
    self.assertTrue(self._tx(self._accel_msg(self.INACTIVE_GAS, active=False)))
    self.assertTrue(self._tx(self._brake_msg(0, active=False)))
    self.assertFalse(self._tx(self._accel_msg(2400)))
    self.assertFalse(self._tx(self._accel_msg(self.MIN_GAS)))
    self.assertFalse(self._tx(self._brake_msg(200)))

  def test_leaf_gas_pressed_blocks(self):
    # driver on the accelerator -> longitudinal not allowed even if engaged
    self.safety.set_controls_allowed(True)
    self.safety.set_gas_pressed_prev(True)
    self.assertFalse(self._tx(self._accel_msg(2400)))
    self.assertTrue(self._tx(self._accel_msg(self.INACTIVE_GAS, active=False)))

  def _heartbeat_msg(self, counter=0, status=0x01):
    dat = bytearray(b"LGW\x01") + bytes([status, counter & 0xF, 0])
    return make_msg(self.GW_BUS, 0x5ff, 8, bytes(dat) + bytes([(0xFF + sum(dat)) & 0xFF]))

  def test_leaf_gateway_must_be_inline(self):
    # a waiting gateway (status 00) sends the heartbeat too: no controls until INLINE
    self._hooks(NissanSafetyFlagsSP.LEAF, NissanSafetyFlags.LONG_CONTROL)
    for _ in range(3):
      self.safety.set_controls_allowed(True)
      self._rx(self._heartbeat_msg(status=0x00))
      self.assertFalse(self.safety.get_controls_allowed())
    # ... and engaging cruise while it waits allows nothing
    self._rx(self._pcm_status_msg(False))
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._accel_msg(2400)))

    # inline: cruise engaging now allows controls
    self._rx(self._heartbeat_msg(status=0x01))
    self._rx(self._pcm_status_msg(False))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._accel_msg(2400)))

    # OP_ACTIVE (bit 1) alone is not INLINE; neither is a frame with a bad checksum
    for msg in (self._heartbeat_msg(status=0x02), make_msg(self.GW_BUS, 0x5ff, 8, b"LGW\x01\x01\x00\x00\x00")):
      self._rx(self._heartbeat_msg(status=0x01))
      self.safety.set_controls_allowed(True)
      self._rx(msg)
      self.assertFalse(self.safety.get_controls_allowed())

    # readiness lost: the next frame of anything drops controls
    self._rx(self._heartbeat_msg(status=0x01))
    self.safety.set_controls_allowed(True)
    self._rx(self._heartbeat_msg(status=0x00))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._accel_msg(2400)))

  def test_leaf_gateway_mirror_blocks_the_cars_request_copy(self):
    # 0x2F9 (the car's copy of the 0x2B0 request) reaches the ADAS unit from exactly one sender: the car, or the
    # gateway while its heartbeat has MIRROR (status bit 2) set
    def fwd(bus=0, addr=0x2f9):
      self._rx(self._pcm_status_msg(False))  # any frame: the forward decision follows an rx, which sets the time
      return self.safety.safety_fwd_hook(bus, addr)

    self._hooks(NissanSafetyFlagsSP.LEAF, NissanSafetyFlags.LONG_CONTROL)
    self.safety.set_timer(1_000_000)
    self.assertEqual(2, fwd())
    for status, blocked in ((0x01, False), (0x05, True), (0x07, True), (0x04, False), (0x03, False), (0x05, True)):
      self._rx(self._heartbeat_msg(status=status))
      self.assertEqual(-1 if blocked else 2, fwd(), f"{status=:#x}")
      # nothing else is held back, in either direction
      for bus, addr in ((0, 0x2f8), (0, 0x2fa), (0, 0x180), (0, 0x285), (2, 0x2f9), (2, 0x2b0), (2, 0x1c3)):
        self.assertEqual(2 if bus == 0 else 0, fwd(bus, addr), f"{status=:#x} {bus=} {addr=:#x}")

    # the heartbeat goes quiet: the car's copy is let through again after five periods
    self.safety.set_timer(1_000_000 + 99_999)
    self.assertEqual(-1, fwd())
    self.safety.set_timer(1_000_000 + 100_000)
    self.assertEqual(2, fwd())
    # ... and held back again with the next heartbeat; a bad checksum is no heartbeat
    self._rx(self._heartbeat_msg(status=0x05))
    self.assertEqual(-1, fwd())
    self._rx(make_msg(self.GW_BUS, 0x5ff, 8, b"LGW\x01\x05\x00\x00\x00"))
    self.assertEqual(2, fwd())

    # across the timer's wrap
    self.safety.set_timer(0xFFFFFFFF - 50_000)
    self._rx(self._heartbeat_msg(status=0x05))
    self.safety.set_timer(40_000)
    self.assertEqual(-1, fwd())
    self.safety.set_timer(60_000)
    self.assertEqual(2, fwd())

    # without the LONG flag the gateway is not listened to: always forwarded
    self._hooks(NissanSafetyFlagsSP.LEAF, 0)
    self._rx(self._heartbeat_msg(status=0x05))
    self.assertEqual(2, fwd())
    self._hooks(NissanSafetyFlagsSP.LEAF, NissanSafetyFlags.LONG_CONTROL)

  def test_leaf_stock_frames(self):
    # golden stock ZE1 frames decode to the limits: idle == inactive, brake marker == min
    self.safety.set_controls_allowed(False)
    self.assertTrue(self._tx(make_msg(self.GW_BUS, 0x2b0, 8, bytes.fromhex("dc53a2ac1b000e03"))))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(make_msg(self.GW_BUS, 0x2b0, 8, bytes.fromhex("a827d5ac5b000e09"))))

  def test_rx_checks_unused_msgs(self):
    self._hooks(NissanSafetyFlagsSP.LEAF, NissanSafetyFlags.LONG_CONTROL)  # as setUp left it, before the heartbeat
    super().test_rx_checks_unused_msgs()

  def _rx_seen(self):
    return [self.safety.safety_a.state.rx_status[i].msg_seen for i in range(self.safety.get_rx_checks_len())]

  def _hooks(self, param_sp, param):
    self.safety.set_current_safety_param_sp(param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.nissan, param)

  def test_leaf_gateway_heartbeat_required(self):
    # long mode monitors the heartbeat as an rx check: if it stops, panda's rx checks
    # go invalid and controls_allowed drops, so no gateway -> no longitudinal
    self._hooks(NissanSafetyFlagsSP.LEAF, NissanSafetyFlags.LONG_CONTROL)
    before = self._rx_seen()
    self.assertTrue(self._rx(self._heartbeat_msg()))
    self.assertEqual(sum(self._rx_seen()) - sum(before), 1)
    # ... only on the gateway bus
    self._hooks(NissanSafetyFlagsSP.LEAF, NissanSafetyFlags.LONG_CONTROL)
    self._rx(make_msg(0, 0x5ff, 8, bytes(8)))
    self.assertEqual(sum(self._rx_seen()), 0)
    # ... and not at all without the LONG flag (lateral-only Leafs need no gateway)
    self._hooks(NissanSafetyFlagsSP.LEAF, 0)
    self._rx(self._heartbeat_msg())
    self.assertEqual(sum(self._rx_seen()), 0)

  def test_long_flag_needs_leaf(self):
    # LONG_CONTROL without the sunnypilot LEAF flag must not open 0x2B0/0x1C3
    self.safety.set_current_safety_param_sp(NissanSafetyFlagsSP.DEFAULT)
    self.safety.set_safety_hooks(CarParams.SafetyModel.nissan, NissanSafetyFlags.LONG_CONTROL)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._accel_msg(self.INACTIVE_GAS, active=False)))
    self.assertFalse(self._tx(self._brake_msg(0, active=False)))


if __name__ == "__main__":
  unittest.main()
