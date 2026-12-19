from opendbc.car import structs
from opendbc.car.subaru.values import CanBus

VisualAlert = structs.CarControl.HUDControl.VisualAlert


def create_steering_control(packer, apply_torque, steer_req):
  values = {
    "LKAS_Output": apply_torque,
    "LKAS_Request": steer_req,
    "SET_1": 1
  }
  return packer.make_can_msg("ES_LKAS", 0, values)


def create_steering_control_angle(packer, apply_torque, steer_req):
  values = {
    "LKAS_Output": apply_torque,
    "LKAS_Request": steer_req,
    "SET_3": 3
  }
  return packer.make_can_msg("ES_LKAS_ANGLE", 0, values)


def create_steering_status(packer):
  return packer.make_can_msg("ES_LKAS_State", 0, {})


def create_es_distance(packer, frame, es_distance_msg, bus, pcm_cancel_cmd, long_enabled = False, brake_cmd = False, cruise_throttle = 0):
  values = {s: es_distance_msg[s] for s in [
    "CHECKSUM",
    "Signal1",
    "Cruise_Fault",
    "Cruise_Throttle",
    "Signal2",
    "Car_Follow",
    "Low_Speed_Follow",
    "Cruise_Soft_Disable",
    "Signal7",
    "Cruise_Brake_Active",
    "Distance_Swap",
    "Cruise_EPB",
    "Signal4",
    "Close_Distance",
    "Signal5",
    "Cruise_Cancel",
    "Cruise_Set",
    "Cruise_Resume",
    "Signal6",
  ]}

  values["COUNTER"] = frame % 0x10

  if long_enabled:
    values["Cruise_Throttle"] = cruise_throttle

    # Do not disable openpilot on Eyesight Soft Disable, if openpilot is controlling long
    values["Cruise_Soft_Disable"] = 0
    values["Cruise_Fault"] = 0

    values["Cruise_Brake_Active"] = brake_cmd

  if pcm_cancel_cmd:
    values["Cruise_Cancel"] = 1
    values["Cruise_Throttle"] = 1818 # inactive throttle

  return packer.make_can_msg("ES_Distance", bus, values)


def create_es_lkas_state(packer, frame, es_lkas_state_msg, enabled, visual_alert, left_line, right_line, left_lane_depart, right_lane_depart):
  values = {s: es_lkas_state_msg[s] for s in [
    "CHECKSUM",
    "LKAS_Alert_Msg",
    "Signal1",
    "LKAS_ACTIVE",
    "LKAS_Dash_State",
    "Signal2",
    "Backward_Speed_Limit_Menu",
    "LKAS_Left_Line_Enable",
    "LKAS_Left_Line_Light_Blink",
    "LKAS_Right_Line_Enable",
    "LKAS_Right_Line_Light_Blink",
    "LKAS_Left_Line_Visible",
    "LKAS_Right_Line_Visible",
    "LKAS_Alert",
    "Signal3",
  ]}

  values["COUNTER"] = frame % 0x10

  # Filter the stock LKAS "Keep hands on wheel" alert
  if values["LKAS_Alert_Msg"] == 1:
    values["LKAS_Alert_Msg"] = 0

  # Filter the stock LKAS sending an audible alert when it turns off LKAS
  if values["LKAS_Alert"] == 27:
    values["LKAS_Alert"] = 0

  # Filter the stock LKAS sending an audible alert when "Keep hands on wheel" alert is active (2020+ models)
  if values["LKAS_Alert"] == 28 and values["LKAS_Alert_Msg"] == 7:
    values["LKAS_Alert"] = 0

  # Filter the stock LKAS sending an audible alert when "Keep hands on wheel OFF" alert is active (2020+ models)
  if values["LKAS_Alert"] == 30:
    values["LKAS_Alert"] = 0

  # Filter the stock LKAS sending "Keep hands on wheel OFF" alert (2020+ models)
  if values["LKAS_Alert_Msg"] == 7:
    values["LKAS_Alert_Msg"] = 0

  # Show Keep hands on wheel alert for openpilot steerRequired alert
  if visual_alert == VisualAlert.steerRequired:
    values["LKAS_Alert_Msg"] = 1

  # Ensure we don't overwrite potentially more important alerts from stock (e.g. FCW)
  if visual_alert == VisualAlert.ldw and values["LKAS_Alert"] == 0:
    if left_lane_depart:
      values["LKAS_Alert"] = 12  # Left lane departure dash alert
    elif right_lane_depart:
      values["LKAS_Alert"] = 11  # Right lane departure dash alert

  if enabled:
    values["LKAS_ACTIVE"] = 1  # Show LKAS lane lines
    values["LKAS_Dash_State"] = 2  # Green enabled indicator
  else:
    values["LKAS_Dash_State"] = 0  # LKAS Not enabled

  values["LKAS_Left_Line_Visible"] = int(left_line)
  values["LKAS_Right_Line_Visible"] = int(right_line)

  return packer.make_can_msg("ES_LKAS_State", CanBus.main, values)


def create_es_dashstatus(packer, frame, dashstatus_msg, enabled, long_enabled, long_active, lead_visible):
  values = {s: dashstatus_msg[s] for s in [
    "CHECKSUM",
    "PCB_Off",
    "LDW_Off",
    "Signal1",
    "Cruise_State_Msg",
    "LKAS_State_Msg",
    "Signal2",
    "Cruise_Soft_Disable",
    "Cruise_Status_Msg",
    "Signal3",
    "Cruise_Distance",
    "Signal4",
    "Conventional_Cruise",
    "Signal5",
    "Cruise_Disengaged_Dash",
    "Cruise_Activated_Dash",
    "Signal6",
    "Cruise_Set_Speed",
    "Cruise_Fault",
    "Cruise_On",
    "Display_Own_Car",
    "Brake_Lights",
    "Car_Follow",
    "Signal7",
    "Far_Distance",
    "Cruise_State",
  ]}

  values["COUNTER"] = frame % 0x10

  if long_enabled:
    values["Cruise_State"] = 0
    # TODO: Cruise_Activated_dash should respect gas pressed and standstill stock behavior
    values["Cruise_Activated_Dash"] = enabled
    values["Cruise_Disengaged_Dash"] = 0
    values["Car_Follow"] = int(lead_visible)

    values["PCB_Off"] = 1 # AEB is not preserved, so show the PCB_Off on dash
    values["LDW_Off"] = 0
    values["Cruise_Fault"] = 0

  # Filter stock LKAS disabled and Keep hands on steering wheel OFF alerts
  if values["LKAS_State_Msg"] in (2, 3):
    values["LKAS_State_Msg"] = 0

  return packer.make_can_msg("ES_DashStatus", CanBus.main, values)


def create_es_brake(packer, frame, es_brake_msg, long_enabled, long_active, brake_value):
  values = {s: es_brake_msg[s] for s in [
    "CHECKSUM",
    "Signal1",
    "Brake_Pressure",
    "AEB_Status",
    "Cruise_Brake_Lights",
    "Cruise_Brake_Fault",
    "Cruise_Brake_Active",
    "Cruise_Activated",
    "Signal3",
  ]}

  values["COUNTER"] = frame % 0x10

  if long_enabled:
    values["Cruise_Brake_Fault"] = 0
    values["Cruise_Activated"] = long_active

    values["Brake_Pressure"] = brake_value

    values["Cruise_Brake_Active"] = brake_value > 0
    values["Cruise_Brake_Lights"] = brake_value >= 70

  return packer.make_can_msg("ES_Brake", CanBus.main, values)


def create_es_status(packer, frame, es_status_msg, long_enabled, long_active, cruise_rpm):
  values = {s: es_status_msg[s] for s in [
    "CHECKSUM",
    "Signal1",
    "Cruise_Fault",
    "Cruise_RPM",
    "Cruise_Activated",
    "Brake_Lights",
    "Cruise_Hold",
    "Signal3",
  ]}

  values["COUNTER"] = frame % 0x10

  if long_enabled:
    values["Cruise_RPM"] = cruise_rpm
    values["Cruise_Fault"] = 0

    values["Cruise_Activated"] = long_active

  return packer.make_can_msg("ES_Status", CanBus.main, values)


def create_es_infotainment(packer, frame, es_infotainment_msg, visual_alert):
  # Filter stock LKAS disabled and Keep hands on steering wheel OFF alerts
  values = {s: es_infotainment_msg[s] for s in [
    "CHECKSUM",
    "LKAS_State_Infotainment",
    "LKAS_Blue_Lines",
    "Signal1",
    "Signal2",
  ]}

  values["COUNTER"] = frame % 0x10

  if values["LKAS_State_Infotainment"] in (3, 4):
    values["LKAS_State_Infotainment"] = 0

  # Show Keep hands on wheel alert for openpilot steerRequired alert
  if visual_alert == VisualAlert.steerRequired:
    values["LKAS_State_Infotainment"] = 3

  # Show Obstacle Detected for fcw
  if visual_alert == VisualAlert.fcw:
    values["LKAS_State_Infotainment"] = 2

  return packer.make_can_msg("ES_Infotainment", CanBus.main, values)


def create_es_highbeamassist(packer):
  values = {
    "HBA_Available": False,
  }

  return packer.make_can_msg("ES_HighBeamAssist", CanBus.main, values)


def create_es_static_1(packer):
  values = {
    "SET_3": 3,
  }

  return packer.make_can_msg("ES_STATIC_1", CanBus.main, values)


def create_es_static_2(packer):
  values = {
    "SET_3": 3,
  }

  return packer.make_can_msg("ES_STATIC_2", CanBus.main, values)


# *** Subaru Pre-global ***

def subaru_preglobal_checksum(packer, values, addr, checksum_byte=7):
  dat = packer.make_can_msg(addr, 0, values)[1]
  return (sum(dat[:checksum_byte]) + sum(dat[checksum_byte+1:])) % 256


def create_preglobal_steering_control(packer, frame, apply_torque, steer_req):
  values = {
    "COUNTER": frame % 0x08,
    "LKAS_Command": apply_torque,
    "LKAS_Active": steer_req,
  }
  values["Checksum"] = subaru_preglobal_checksum(packer, values, "ES_LKAS")

  return packer.make_can_msg("ES_LKAS", CanBus.main, values)


def create_preglobal_es_distance(packer, cruise_button, es_distance_msg, cruise_throttle=None, brake_active=None,
                                 low_speed_mode=False, lead_visible=False):
  values = {s: es_distance_msg[s] for s in [
    "Cruise_Throttle",
    "Signal1",
    "Car_Follow",
    "Signal2",
    "Cruise_Brake_Active",
    "Distance_Swap",
    "Standstill",
    "Signal3",
    "Close_Distance",
    "Signal4",
    "Standstill_2",
    "Cruise_Fault",
    "Signal5",
    "COUNTER",
    "Signal6",
    "Cruise_Button",
    "Signal7",
  ]}

  values["Cruise_Button"] = cruise_button
  if cruise_throttle is not None:
    values["Cruise_Throttle"] = int(cruise_throttle)
    values["Cruise_Brake_Active"] = int(bool(brake_active))
    values["Cruise_Fault"] = 0
    # Signal2 is a speed-mode flag while cruise is engaged: stock is 1 below ~11.45 m/s and
    # 0 above, independent of lead or braking (2/3 only appear once cruise is off). The car
    # cancels cruise when it disagrees with speed (0 at 8.4 m/s, 1 while braking at 13+ m/s).
    values["Signal2"] = int(bool(low_speed_mode))
    values["Car_Follow"] = int(bool(lead_visible))
    # Signal1 is 2 on essentially every stock engaged frame. EyeSight cycles it 2/3 under our
    # fiction, because the throttle feedback it sees is ours, not its command; copying that
    # toggling pulses the car's throttle authority while our Cruise_Throttle is steady
    # (route 00000047). Hold it at the stock engaged value.
    values["Signal1"] = 2
  values["Checksum"] = subaru_preglobal_checksum(packer, values, "ES_Distance")

  return packer.make_can_msg("ES_Distance", CanBus.main, values)


def create_preglobal_es_brake(packer, es_brake_msg, active, brake_value):
  values = {s: es_brake_msg[s] for s in [
    "Brake_Pressure",
    "Cruise_Brake_Lights",
    "Cruise_Fault",
    "Cruise_Brake_Active",
    "Cruise_Activated",
    "SET_1",
    "COUNTER",
  ]}

  values["Brake_Pressure"] = int(brake_value)
  values["Cruise_Brake_Active"] = int(brake_value > 0)
  values["Cruise_Brake_Lights"] = int(brake_value >= 70)  # matches EyeSight on 99% of logged frames
  # Until openpilot is driving, keep EyeSight's own flag so the car's cruise state still engages.
  values["Cruise_Activated"] = int(active or values["Cruise_Activated"])
  values["Cruise_Fault"] = 0
  values["Checksum"] = subaru_preglobal_checksum(packer, values, "ES_Brake")

  return packer.make_can_msg("ES_Brake", CanBus.main, values)


def create_preglobal_es_status(packer, es_status_msg, active, cruise_rpm, brake_active=False):
  values = {s: es_status_msg[s] for s in [
    "Brake",
    "Cruise_Activated",
    "Cruise_RPM",
    "COUNTER",
  ]}

  values["Cruise_RPM"] = int(cruise_rpm)
  values["Cruise_Activated"] = int(active or values["Cruise_Activated"])
  # Mirror the brake we actually apply. Stock sets Brake=1 whenever Brake_Pressure>0;
  # leaving EyeSight's copy (0 while it thinks it is throttling) contradicts ES_Brake/ES_Distance.
  values["Brake"] = int(bool(brake_active))
  # Checksum is byte 4 on this message, not the last byte.
  values["Checksum"] = subaru_preglobal_checksum(packer, values, "ES_Status", checksum_byte=4)

  return packer.make_can_msg("ES_Status", CanBus.main, values)


def create_preglobal_es_dashstatus(es_dashstatus_raw: bytes, mask_eyesight_fault: bool = False):
  """Replace cam ES_DashStatus on the car bus with LKAS/hands-on bits cleared.

  Forester-only. Stock 0x163 is panda-blocked; re-TX the raw cam frame with:
  - LKAS_Button (bit 38) cleared so stock Eyesight does not latch from the button
  - Keep_Hands_On_Wheel (bits 34-35) cleared so the cluster does not chime
    "take the wheel" while MADS is steering (Eyesight still thinks LKAS is active)
  When mask_eyesight_fault is set (openpilot long), also force:
  - Not_Ready_Startup (bits 4-5) cleared
  - Cruise_On (bit 16) set
  - unnamed bit 36 cleared (0 in all healthy stock frames, set only on EyeSight fault)
  so EyeSight's own fault state never reaches the car/cluster while we spoof long.
  Other undefined bits stay intact for EPS/cluster. No checksum on Forester ES_DashStatus.
  """
  dat = bytearray(es_dashstatus_raw)
  dat[4] &= ~((1 << 2) | (1 << 3))  # Keep_Hands_On_Wheel : 34|2@1+
  dat[4] &= ~(1 << 6)  # LKAS_Button : 38|1@1+
  if mask_eyesight_fault:
    dat[0] &= ~(0x3 << 4)  # Not_Ready_Startup : 4|2@1+
    dat[2] |= 1 << 0  # Cruise_On : 16|1@1+
    dat[4] &= ~(1 << 4)  # unnamed fault bit : 36|1@1+
  return 0x163, bytes(dat), CanBus.main


def create_preglobal_es_static_1(counter: int):
  """Healthy Forester EyeSight 0x325 (ES_STATIC_1) layout for openpilot long.

  Stock is 10 Hz: [counter, counter+0x40, 0xc0, 0...]. EyeSight switches byte2 away
  from 0xc0 when it faults; we keep the healthy layout so the car never sees that.
  """
  c = int(counter) & 0xF
  dat = bytes([c, c + 0x40, 0xC0, 0, 0, 0, 0, 0])
  return 0x325, dat, CanBus.main


def create_preglobal_es_22a(es_22a_raw: bytes, counter: int):
  """Re-TX Forester EyeSight 0x22a for openpilot long with our own continuing counters.

  Stock is 10 Hz: [counter, counter+2, signal..., 0, 0, 0x80, 0xff, 0x7f, 0]. Other
  payload bytes are copied from the latest cam frame; only the counter pair is ours,
  so an EyeSight counter jump at its fault never reaches the car.
  """
  if len(es_22a_raw) == 8:
    dat = bytearray(es_22a_raw)
  else:
    dat = bytearray([0, 2, 0, 0, 0x80, 0xFF, 0x7F, 0])
  c = int(counter) & 0xFF
  dat[0] = c
  dat[1] = (c + 2) & 0xFF
  return 0x22A, bytes(dat), CanBus.main


def create_preglobal_brake_type(brake_type_raw: bytes, cam_brake_active: bool, cam_brake_lights: bool):
  """The car's Brake_Type (0xD3) for the camera, saying the camera's own cruise brake request.

  EyeSight faults ~0.5 s after Brake_Cruise_On (bit 42) stops following its ES_Brake, and ~1 s
  after Brake_Light (bit 21) comes on while its ES_Brake is inactive and the pedal is up
  (route 00000047: light on at 89.57 s, fault at 90.64 s). The light bit follows the camera's
  Cruise_Brake_Lights, not Cruise_Brake_Active: in stock route 0000002f the car's Brake_Light
  is 0 on 96.5% of gentle-braking frames (active=1, lights=0) and 1 on 98.6% of frames once
  Cruise_Brake_Lights sets. The driver's pedal bit also forces the light. Everything else is
  the car's frame, counter included. The frame keeps odd parity in bit 7.
  """
  dat = bytearray(brake_type_raw)
  if cam_brake_active:
    dat[5] |= 1 << 2
  else:
    dat[5] &= ~(1 << 2)
  if cam_brake_lights or dat[5] & (1 << 6):
    dat[2] |= 1 << 5
  else:
    dat[2] &= ~(1 << 5)
  if int.from_bytes(dat, "little").bit_count() % 2 == 0:
    dat[0] ^= 1 << 7
  return 0xD3, bytes(dat), CanBus.camera


def create_preglobal_throttle(throttle_raw: bytes, gas_tap_pedal: int):
  """The car's Throttle (0x140) for the camera, with a gas tap that releases its standstill hold.

  The Forester's Throttle has no parity bit (bit counts are evenly odd and even), so only
  Throttle_Pedal changes, and only when the driver's pedal is up.
  """
  dat = bytearray(throttle_raw)
  if gas_tap_pedal and dat[0] == 0:
    dat[0] = gas_tap_pedal
  return 0x140, bytes(dat), CanBus.camera


def subaru_checksum(address: int, sig, d: bytearray) -> int:
  s = 0
  addr = address
  while addr:
    s += addr & 0xFF
    addr >>= 8
  for i in range(1, len(d)):
    s += d[i]
  return s & 0xFF
