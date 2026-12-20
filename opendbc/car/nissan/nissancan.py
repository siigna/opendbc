from opendbc.car import CanData
from opendbc.car.crc import CRC8J1850, mk_crc8_fun
from opendbc.car.nissan.values import CAR

# Bus the leaf-gw gateway taps to read these frames (V-CAN; the comma already
# drives it for steering). Which V-CAN segment / panda bus is a bench check.
LEAF_LONG_BUS = 2
# The gateway's 50 Hz heartbeat on LEAF_LONG_BUS: longitudinal is offered only when
# the fingerprint saw it, and panda drops control if it stops.
LEAF_GW_HEARTBEAT = 0x5FF
# 0x180 follows T ~160 ms later; the controller checks the car is doing what it sent.
# Panda bus 0 on the Nissan A harness, bus 1 on the IC harness.
LEAF_FEEDBACK_ADDR = 0x180

# TODO: add this checksum to the CANPacker
nissan_checksum = mk_crc8_fun(CRC8J1850, init_crc=0x00, xor_out=0xFF)


def create_steering_control(packer, apply_torque, frame, steer_on, lkas_max_torque):
  values = {
    "COUNTER": frame % 0x10,
    "DESIRED_ANGLE": apply_torque,
    "SET_0x80_2": 0x80,
    "SET_0x80": 0x80,
    "MAX_TORQUE": lkas_max_torque if steer_on else 0,
    "LKA_ACTIVE": steer_on,
  }

  dat = packer.make_can_msg("LKAS", 0, values)[1]

  values["CHECKSUM"] = nissan_checksum(dat[:7])
  return packer.make_can_msg("LKAS", 0, values)


def create_acc_cancel_cmd(packer, car_fingerprint, cruise_throttle_msg):
  values = {s: cruise_throttle_msg[s] for s in [
    "COUNTER",
    "PROPILOT_BUTTON",
    "CANCEL_BUTTON",
    "GAS_PEDAL_INVERTED",
    "SET_BUTTON",
    "RES_BUTTON",
    "FOLLOW_DISTANCE_BUTTON",
    "NO_BUTTON_PRESSED",
    "GAS_PEDAL",
    "USER_BRAKE_PRESSED",
    "NEW_SIGNAL_2",
    "GAS_PRESSED_INVERTED",
    "unsure1",
    "unsure2",
    "unsure3",
  ]}
  can_bus = 1 if car_fingerprint == CAR.NISSAN_ALTIMA else 2

  values["CANCEL_BUTTON"] = 1
  values["NO_BUTTON_PRESSED"] = 0
  values["PROPILOT_BUTTON"] = 0
  values["SET_BUTTON"] = 0
  values["RES_BUTTON"] = 0
  values["FOLLOW_DISTANCE_BUTTON"] = 0

  return packer.make_can_msg("CRUISE_THROTTLE", can_bus, values)


def create_cancel_msg(packer, cancel_msg, cruise_cancel):
  values = {s: cancel_msg[s] for s in [
    "CANCEL_SEATBELT",
    "NEW_SIGNAL_1",
    "NEW_SIGNAL_2",
    "NEW_SIGNAL_3",
  ]}

  if cruise_cancel:
    values["CANCEL_SEATBELT"] = 1

  return packer.make_can_msg("CANCEL_MSG", 2, values)


def create_lkas_hud_msg(packer, lkas_hud_msg, enabled, left_line, right_line, left_lane_depart, right_lane_depart):
  values = {s: lkas_hud_msg[s] for s in [
    "LARGE_WARNING_FLASHING",
    "SIDE_RADAR_ERROR_FLASHING1",
    "SIDE_RADAR_ERROR_FLASHING2",
    "LEAD_CAR",
    "LEAD_CAR_ERROR",
    "FRONT_RADAR_ERROR",
    "FRONT_RADAR_ERROR_FLASHING",
    "SIDE_RADAR_ERROR_FLASHING3",
    "LKAS_ERROR_FLASHING",
    "SAFETY_SHIELD_ACTIVE",
    "RIGHT_LANE_GREEN_FLASH",
    "LEFT_LANE_GREEN_FLASH",
    "FOLLOW_DISTANCE",
    "AUDIBLE_TONE",
    "SPEED_SET_ICON",
    "SMALL_STEERING_WHEEL_ICON",
    "unknown59",
    "unknown55",
    "unknown26",
    "unknown28",
    "unknown31",
    "SET_SPEED",
    "unknown43",
    "unknown08",
    "unknown05",
    "unknown02",
  ]}

  values["RIGHT_LANE_YELLOW_FLASH"] = 1 if right_lane_depart else 0
  values["LEFT_LANE_YELLOW_FLASH"] = 1 if left_lane_depart else 0

  values["LARGE_STEERING_WHEEL_ICON"] = 2 if enabled else 0
  values["RIGHT_LANE_GREEN"] = 1 if right_line and enabled else 0
  values["LEFT_LANE_GREEN"] = 1 if left_line and enabled else 0

  return packer.make_can_msg("PROPILOT_HUD", 0, values)


def create_lkas_hud_info_msg(packer, lkas_hud_info_msg, steer_hud_alert):
  values = {s: lkas_hud_info_msg[s] for s in [
    "NA_HIGH_ACCEL_TEMP",
    "SIDE_RADAR_NA_HIGH_CABIN_TEMP",
    "SIDE_RADAR_MALFUNCTION",
    "LKAS_MALFUNCTION",
    "FRONT_RADAR_MALFUNCTION",
    "SIDE_RADAR_NA_CLEAN_REAR_CAMERA",
    "NA_POOR_ROAD_CONDITIONS",
    "CURRENTLY_UNAVAILABLE",
    "SAFETY_SHIELD_OFF",
    "FRONT_COLLISION_NA_FRONT_RADAR_OBSTRUCTION",
    "PEDAL_MISSAPPLICATION_SYSTEM_ACTIVATED",
    "SIDE_IMPACT_NA_RADAR_OBSTRUCTION",
    "WARNING_DO_NOT_ENTER",
    "SIDE_IMPACT_SYSTEM_OFF",
    "SIDE_IMPACT_MALFUNCTION",
    "FRONT_COLLISION_MALFUNCTION",
    "SIDE_RADAR_MALFUNCTION2",
    "LKAS_MALFUNCTION2",
    "FRONT_RADAR_MALFUNCTION2",
    "PROPILOT_NA_MSGS",
    "BOTTOM_MSG",
    "HANDS_ON_WHEEL_WARNING",
    "WARNING_STEP_ON_BRAKE_NOW",
    "PROPILOT_NA_FRONT_CAMERA_OBSTRUCTED",
    "PROPILOT_NA_HIGH_CABIN_TEMP",
    "WARNING_PROPILOT_MALFUNCTION",
    "ACC_UNAVAILABLE_HIGH_CABIN_TEMP",
    "ACC_NA_FRONT_CAMERA_IMPARED",
    "unknown07",
    "unknown10",
    "unknown15",
    "unknown23",
    "unknown19",
    "unknown31",
    "unknown32",
    "unknown46",
    "unknown61",
    "unknown55",
    "unknown50",
  ]}

  if steer_hud_alert:
    values["HANDS_ON_WHEEL_WARNING"] = 1

  return packer.make_can_msg("PROPILOT_HUD_INFO_MSG", 0, values)


def create_accel_command(command, frame, active):
  """Leaf ADAS propulsion/regen request (0x2B0). command = T, higher = more decel.
  leaf-gw re-stamps the counter and stock state byte and re-emits it on Chassis CAN."""
  t = int(min(max(int(command), 0), 4095))
  inverse = (~t) & 0xFFF
  aux = 2 if t == 3415 else 0   # stock pairs the friction-brake marker with aux 2
  dat = bytes([
    inverse & 0xFF,
    (((inverse >> 8) & 0xF) << 4) | (t & 0xF),
    (t >> 4) & 0xFF,
    0xAC,
    0x5B if active else 0x1B,
    0x00,
    ((frame & 0xF) << 4) | 0xE,
    (aux << 2) | ((~aux) & 0x3),
  ])
  return CanData(0x2B0, dat, LEAF_LONG_BUS)


def create_brake_command(pressure, frame, active, brake_mode):
  """Leaf ADAS friction-brake request (0x1C3), pressure in 0.5-count units."""
  pressure = int(pressure)
  dat = bytearray(8)
  dat[0] = (pressure >> 4) & 0x3F
  dat[1] = (pressure & 0xF) << 4
  dat[4] = 0x64
  dat[5] = (0x80 if active else 0) | (0x04 if brake_mode else 0) | (frame & 0x3)
  dat[6] = 0xFF
  dat[7] = (0x01 + 0xC3 + sum(dat[:7])) & 0xFF
  return CanData(0x1C3, bytes(dat), LEAF_LONG_BUS)
