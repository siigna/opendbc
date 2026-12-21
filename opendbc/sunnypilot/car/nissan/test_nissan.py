"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest

from opendbc.testing import parameterized

from opendbc.can import CANPacker, CANParser

from opendbc.car import CanData, DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.nissan.carcontroller import FollowMonitor
from opendbc.car.nissan.nissancan import LEAF_FEEDBACK_ADDR, LEAF_GW_HEARTBEAT, LEAF_LONG_BUS, create_accel_command, create_brake_command
from opendbc.car.nissan.values import CAR, CarControllerParams, NissanSafetyFlags
from opendbc.sunnypilot.car.nissan.values import NissanSafetyFlagsSP

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState
LEAFS = (CAR.NISSAN_LEAF, CAR.NISSAN_LEAF_IC)


def feedback_bus(car_name):
  # 0x180 is on panda bus 0 with the Nissan A harness (Leaf), bus 1 with the IC harness
  return 0 if car_name == CAR.NISSAN_LEAF else 1


def get_interface(car_name, alpha_long, heartbeat_bus=LEAF_LONG_BUS, fb_bus="auto"):
  fingerprint = gen_empty_fingerprint()
  if heartbeat_bus is not None:
    fingerprint[heartbeat_bus][LEAF_GW_HEARTBEAT] = 8
  fb_bus = feedback_bus(car_name) if fb_bus == "auto" else fb_bus
  if fb_bus is not None:
    fingerprint[fb_bus][LEAF_FEEDBACK_ADDR] = 8
  CarInterface = interfaces[car_name]
  CP = CarInterface.get_params(car_name, fingerprint, [], alpha_long, False, False)
  CP_SP = CarInterface.get_params_sp(CP, car_name, fingerprint, [], alpha_long, False, False)
  return CarInterface(CP, CP_SP)


def run(CI, CC, CC_SP, frames, cruise_enabled=True):
  CC = CC.as_reader()
  sends = []
  for i in range(frames):
    CI.update([])
    CI.CS.out.cruiseState.enabled = cruise_enabled
    _, can = CI.apply(CC, CC_SP, int(i * 1e7))
    sends += can
  return sends


class TestNissanLeafLongitudinal(unittest.TestCase):

  @parameterized("car_name, alpha_long", [(c, a) for c in CAR for a in (True, False)])
  def test_params(self, car_name, alpha_long):
    CI = get_interface(car_name, alpha_long)
    CP, CP_SP = CI.CP, CI.CP_SP
    is_leaf = car_name in LEAFS
    long = is_leaf and alpha_long

    self.assertEqual(CP.alphaLongitudinalAvailable, is_leaf)
    self.assertEqual(CP.openpilotLongitudinalControl, long)
    # stock ICC engagement gates openpilot longitudinal too
    self.assertTrue(CP.pcmCruise)
    self.assertFalse(CP.autoResumeSng)
    self.assertEqual(bool(CP.safetyConfigs[0].safetyParam & NissanSafetyFlags.LONG_CONTROL), long)
    self.assertEqual(bool(CP_SP.safetyParam & NissanSafetyFlagsSP.LEAF), is_leaf)
    # ICBM spoofs cruise buttons: off with openpilot longitudinal, unchanged otherwise
    self.assertEqual(CP_SP.intelligentCruiseButtonManagementAvailable, car_name != CAR.NISSAN_ALTIMA and not long)

  @parameterized("car_name, heartbeat_bus", [(c, b) for c in LEAFS for b in (None, 0, 1)])
  def test_long_needs_gateway_heartbeat(self, car_name, heartbeat_bus):
    # heartbeat absent, or on the wrong bus: no longitudinal, no LONG flag, ICBM stays available
    CI = get_interface(car_name, True, heartbeat_bus)
    self.assertFalse(CI.CP.alphaLongitudinalAvailable)
    self.assertFalse(CI.CP.openpilotLongitudinalControl)
    self.assertFalse(CI.CP.safetyConfigs[0].safetyParam & NissanSafetyFlags.LONG_CONTROL)
    self.assertTrue(CI.CP_SP.intelligentCruiseButtonManagementAvailable)

  @parameterized("car_name, fb_bus", [(CAR.NISSAN_LEAF, None), (CAR.NISSAN_LEAF, 1),
                                      (CAR.NISSAN_LEAF_IC, None), (CAR.NISSAN_LEAF_IC, 0)])
  def test_long_needs_feedback_frame(self, car_name, fb_bus):
    # 0x180 absent, or on the other harness's bus: no longitudinal, no LONG flag
    CI = get_interface(car_name, True, fb_bus=fb_bus)
    self.assertFalse(CI.CP.alphaLongitudinalAvailable)
    self.assertFalse(CI.CP.openpilotLongitudinalControl)
    self.assertFalse(CI.CP.safetyConfigs[0].safetyParam & NissanSafetyFlags.LONG_CONTROL)

  def test_accel_frames_match_stock(self):
    # stock ZE1 frames (public route): idle, friction-brake marker, neutral
    self.assertEqual(create_accel_command(CarControllerParams.PROPILOT_INACTIVE_RAW, 0, False).dat.hex(), "dc53a2ac1b000e03")
    self.assertEqual(create_accel_command(CarControllerParams.PROPILOT_BRAKE_RAW, 0, True).dat.hex(), "a827d5ac5b000e09")
    self.assertEqual(create_accel_command(2304, 0, True).dat.hex(), "ff6090ac5b000e03")

  @parameterized("car_name", LEAFS)
  def test_long_frames(self, car_name):
    CI = get_interface(car_name, True)
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True)
    CC.actuators.accel = 0.0
    sends = run(CI, CC, structs.CarControlSP(), 1)
    by_addr = {(addr, bus): dat for addr, dat, bus in sends}
    # golden bytes from leaf_gw_long: accel 0 -> T 2528, no friction brake
    self.assertEqual(by_addr[(0x2b0, 2)].hex(), "1f609eac5b000e03")
    self.assertEqual(by_addr[(0x1c3, 2)].hex(), "000000006400ff27")

    # below PROPILOT_ACCEL_MIN: stock friction-brake marker + pressure 322 (frame 0 again: fresh interface)
    CI = get_interface(car_name, True)
    CC.actuators.accel = -2.0
    sends = run(CI, CC, structs.CarControlSP(), 1)
    by_addr = {(addr, bus): dat for addr, dat, bus in sends}
    self.assertEqual(by_addr[(0x2b0, 2)].hex(), "a827d5ac5b000e09")
    self.assertEqual(by_addr[(0x1c3, 2)].hex(), "142000006484ffdf")

    CC.longActive = False
    sends = run(CI, CC, structs.CarControlSP(), 1)
    by_addr = {(addr, bus): dat for addr, dat, bus in sends}
    # disengaged: the stock idle frame (counter nibble aside)
    self.assertEqual(by_addr[(0x2b0, 2)].hex(), "dc53a2ac1b001e03")

  @parameterized("car_name", [(c,) for c in LEAFS])
  def test_stopping_holds_max_brake(self, car_name):
    # CarParams.vEgoStopping is deprecated on this base: reading it crashed card at the first stop
    CI = get_interface(car_name, True)
    CC = structs.CarControl(enabled=True, latActive=True, longActive=True)
    CC.actuators.longControlState = structs.CarControl.Actuators.LongControlState.stopping
    by_addr = {addr: dat for addr, dat, _ in run(CI, CC, structs.CarControlSP(), 1)}
    self.assertEqual(by_addr[0x1c3], create_brake_command(CarControllerParams.BRAKE_MAX, 0, True, True).dat)

  @parameterized("car_name, alpha_long", [(c, a) for c in LEAFS for a in (True, False)])
  def test_no_long_frames_without_long(self, car_name, alpha_long):
    CI = get_interface(car_name, alpha_long)
    CC = structs.CarControl(enabled=True, latActive=True, longActive=alpha_long)
    addrs = {addr for addr, _, _ in run(CI, CC, structs.CarControlSP(), 4)}
    self.assertEqual({0x2b0, 0x1c3} & addrs, {0x2b0, 0x1c3} if alpha_long else set())

  @parameterized("car_name, alpha_long", [(c, a) for c in LEAFS for a in (True, False)])
  def test_icbm_buttons(self, car_name, alpha_long):
    # an ICBM request must never become a spoofed SET/RES press under openpilot longitudinal
    CI = get_interface(car_name, alpha_long)
    CC = structs.CarControl(enabled=True, latActive=True, longActive=alpha_long)
    CC_SP = structs.CarControlSP()
    CC_SP.intelligentCruiseButtonManagement.sendButton = SendButtonState.increase
    sends = [(addr, dat, bus) for addr, dat, bus in run(CI, CC, CC_SP, 50) if addr == 0x239 and bus == 2]
    self.assertTrue(sends)

    cp = CANParser("nissan_leaf_2018_generated", [("CRUISE_THROTTLE", 0)], 2)
    res_pressed = False
    for i, s in enumerate(sends):
      cp.update([(int(i * 2e7), [s])])
      res_pressed |= any(cp.vl_all["CRUISE_THROTTLE"]["RES_BUTTON"])
    self.assertEqual(res_pressed, not alpha_long)


def heartbeat(status, counter):
  """The gateway's 0x5FF exactly as it sends it: 'LGW' version status counter 0 checksum."""
  dat = b"LGW\x01" + bytes([status, counter & 0xFF, 0])
  return CanData(LEAF_GW_HEARTBEAT, dat + bytes([(0xFF + sum(dat)) & 0xFF]), LEAF_LONG_BUS)


def drive(car_name, car_t, accel, frames=200, dt=DT_CTRL, gw_status=lambda i: 0x01):
  """Run the real interface at 10 m/s: openpilot asks for `accel`, the car reports
  (via 0x180) acting on T `car_t`. gw_status(frame) is the gateway's heartbeat
  status, None for no heartbeat. Returns accFaulted per frame."""
  CI = get_interface(car_name, True)
  packer = CANPacker("nissan_leaf_2018_generated")
  CC = structs.CarControl(enabled=True, latActive=True, longActive=True)
  CC.actuators.accel = accel
  CC = CC.as_reader()
  d = round(-0.796 * car_t + 2067.1)
  now, faults = 0, []
  CI.update([(now, [])])  # the parsers pick up a message from the second update on (first use subscribes it)
  for i in range(frames):
    msgs = [packer.make_can_msg("WHEEL_SPEEDS_REAR", 0, {"WHEEL_SPEED_RR": 36, "WHEEL_SPEED_RL": 36}),   # 36 km/h
            packer.make_can_msg("WHEEL_SPEEDS_FRONT", 0, {"WHEEL_SPEED_FR": 36, "WHEEL_SPEED_FL": 36}),
            packer.make_can_msg("PROPULSION_FEEDBACK", feedback_bus(car_name), {"D": d})]
    if gw_status(i) is not None:
      msgs.append(heartbeat(gw_status(i), i))
    out, _ = CI.update([(now, msgs)])
    faults.append(out.accFaulted)
    CI.apply(CC, structs.CarControlSP(), now)
    now += int(dt * 1e9)
  return faults


class TestNissanLeafFollowCheck(unittest.TestCase):

  @parameterized("car_name", LEAFS)
  def test_faults_when_car_slows_less_than_asked(self, car_name):
    # openpilot asks for -0.5 m/s^2 (T ~2730) but the car acts on T 2528 (~0): not relaying
    faults = drive(car_name, car_t=2528, accel=-0.5)
    self.assertFalse(any(faults[:110]))
    self.assertTrue(all(faults[130:]))

  @parameterized("car_name", LEAFS)
  def test_quiet_when_car_follows_or_slows_more(self, car_name):
    self.assertFalse(any(drive(car_name, car_t=2730, accel=-0.5)))   # follows
    self.assertFalse(any(drive(car_name, car_t=2784, accel=0.0)))    # slows more than asked: stock winning

  @parameterized("car_name", LEAFS)
  def test_waits_for_inline_gateway(self, car_name):
    # the heartbeat with status 00 (gateway waiting, relay closed) is not readiness:
    # faulted until INLINE, clear while inline, faulted again when it is lost
    faults = drive(car_name, car_t=2730, accel=-0.5, frames=300, gw_status=lambda i: 0x01 if 100 <= i < 200 else 0x00)
    self.assertTrue(all(faults[:100]) and not any(faults[101:200]) and all(faults[201:]))
    # OP_ACTIVE (bit 1) alone is not INLINE; no heartbeat at all is not either
    self.assertTrue(all(drive(car_name, car_t=2730, accel=-0.5, frames=50, gw_status=lambda i: 0x02)))
    self.assertTrue(all(drive(car_name, car_t=2730, accel=-0.5, frames=50, gw_status=lambda i: None)))

  def test_no_clock_never_crashes(self):
    # a missing timestamp must not raise in the controller, and can't fault
    self.assertFalse(FollowMonitor().update(2730, 2528.0, True, True, None))

  @parameterized("car_name, dt", [(c, dt) for c in LEAFS for dt in (0.01, 0.02)])
  def test_timing_is_rate_independent(self, car_name, dt):
    # same ~1.16 s to fault whether the controller runs at 100 Hz or 50 Hz
    faults = drive(car_name, car_t=2528, accel=-0.5, frames=round(2.0 / dt), dt=dt)
    self.assertIn(True, faults)
    self.assertTrue(1.1 <= faults.index(True) * dt <= 1.3, (dt, faults.index(True) * dt))


if __name__ == "__main__":
  unittest.main()
