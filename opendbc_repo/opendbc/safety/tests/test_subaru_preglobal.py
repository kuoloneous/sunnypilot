#!/usr/bin/env python3
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.subaru.values import SubaruSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety


class TestSubaruPreglobalSafety(common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest):
  FLAGS = 0
  DBC = "subaru_outback_2015_generated"
  TX_MSGS = [[0x161, 0], [0x164, 0], [0x163, 0], [0x787, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x164, 0x161, 0x163)}
  FWD_BLACKLISTED_ADDRS = {2: [0x161, 0x164, 0x163]}

  MAX_RATE_UP = 50
  MAX_RATE_DOWN = 70
  MAX_TORQUE_LOOKUP = [0], [2047]

  MAX_RT_DELTA = 940

  DRIVER_TORQUE_ALLOWANCE = 75
  DRIVER_TORQUE_FACTOR = 10

  def setUp(self):
    self.packer = CANPackerSafety(self.DBC)
    # Forester pre-global ES_DashStatus (0x163) carries LKAS_Button; outback DBCs do not.
    self.packer_forester = CANPackerSafety("subaru_forester_2017_generated")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.subaruPreglobal, self.FLAGS)
    self.safety.init_tests()

  def _set_prev_torque(self, t):
    self.safety.set_desired_torque_last(t)
    self.safety.set_rt_torque_last(t)

  def _torque_driver_msg(self, torque):
    values = {"Steer_Torque_Sensor": torque}
    return self.packer.make_can_msg_safety("Steering_Torque", 0, values)

  def _speed_msg(self, speed):
    # subaru safety doesn't use the scaled value, so undo the scaling
    values = {s: speed*0.0592 for s in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("Wheel_Speeds", 0, values)

  def _user_brake_msg(self, brake):
    values = {"Brake_Pedal": brake}
    return self.packer.make_can_msg_safety("Brake_Pedal", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"LKAS_Command": torque, "LKAS_Active": steer_req}
    return self.packer.make_can_msg_safety("ES_LKAS", 0, values)

  def _user_gas_msg(self, gas):
    values = {"Throttle_Pedal": gas}
    return self.packer.make_can_msg_safety("Throttle", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"Cruise_Activated": enable}
    return self.packer.make_can_msg_safety("CruiseControl", 0, values)

  def _lkas_button_msg(self, enabled):
    # Only the Forester config rx-whitelists ES_DashStatus, so other pre-global cars have no MADS button.
    raise NotImplementedError


class TestSubaruPreglobalReversedDriverTorqueSafety(TestSubaruPreglobalSafety):
  FLAGS = SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE
  DBC = "subaru_outback_2019_generated"


class TestSubaruPreglobalForesterLkasButtonSafety(TestSubaruPreglobalSafety):
  """Forester: cam ES_DashStatus is rx-whitelisted so LKAS_Button can engage MADS lateral."""
  FLAGS = (SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE |
           SubaruSafetyFlags.PREGLOBAL_LKAS_BUTTON)
  DBC = "subaru_forester_2017_generated"

  def _lkas_button_msg(self, enabled):
    values = {"LKAS_Button": enabled}
    return self.packer_forester.make_can_msg_safety("ES_DashStatus", 2, values)

  def test_engage_with_brake_pressed(self):
    # The generic test sends one button frame. The Forester button is a latch whose first
    # frame only seeds the state, so seed with a frame first.
    for enable_mads in (True, False):
      for pause_lateral_on_brake in (True, False):
        with self.subTest(enable_mads=enable_mads, pause_lateral_on_brake=pause_lateral_on_brake):
          self.safety.set_safety_hooks(CarParams.SafetyModel.subaruPreglobal, self.FLAGS)
          self.safety.init_tests()
          self.safety.set_mads_params(enable_mads, False, pause_lateral_on_brake)
          self._rx(self._lkas_button_msg(False))
          self._rx(self._user_brake_msg(True))
          self._rx(self._lkas_button_msg(True))
          self._rx(self._speed_msg(0))
          self.assertEqual(enable_mads and not pause_lateral_on_brake, self.safety.get_controls_allowed_lateral())

  def test_lkas_button_either_edge_engages_lateral(self):
    # Stock button toggles a latch. Both 0→1 and 1→0 must request lateral,
    # after a seed frame that must not itself engage.
    for start, end in ((0, 1), (1, 0)):
      with self.subTest(start=start, end=end):
        self.safety.set_safety_hooks(CarParams.SafetyModel.subaruPreglobal, self.FLAGS)
        self.safety.init_tests()
        self.safety.set_mads_params(True, False, False)
        self.safety.set_controls_allowed_lateral(False)
        self._rx(self._lkas_button_msg(start))
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self._rx(self._lkas_button_msg(end))
        self.assertTrue(self.safety.get_controls_allowed_lateral())


class TestSubaruPreglobalForesterLongSafety(TestSubaruPreglobalForesterLkasButtonSafety, common.LongitudinalGasBrakeSafetyTest):
  FLAGS = (SubaruSafetyFlags.PREGLOBAL_REVERSED_DRIVER_TORQUE |
           SubaruSafetyFlags.PREGLOBAL_LKAS_BUTTON |
           SubaruSafetyFlags.LONG)
  TX_MSGS = [[0x161, 0], [0x164, 0], [0x163, 0], [0x787, 2], [0x160, 0], [0x162, 0], [0x325, 0], [0x22A, 0],
             [0xD3, 2], [0x140, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x164, 0x161, 0x163, 0x160, 0x162, 0x325, 0x22A), 2: (0xD3, 0x140)}
  FWD_BLACKLISTED_ADDRS = {0: [0xD3, 0x140], 2: [0x161, 0x164, 0x163, 0x160, 0x162, 0x325, 0x22A]}

  MIN_GAS = 808
  MAX_GAS = 4000
  INACTIVE_GAS = 808
  MIN_POSSIBLE_GAS = 0
  MAX_POSSIBLE_GAS = 4096
  MAX_BRAKE = 500
  MAX_POSSIBLE_BRAKE = 65536

  def _send_gas_msg(self, gas):
    values = {"Cruise_Throttle": gas}
    return self.packer.make_can_msg_safety("ES_Distance", 0, values)

  def _send_brake_msg(self, brake):
    values = {"Brake_Pressure": brake}
    return self.packer.make_can_msg_safety("ES_Brake", 0, values)

  def test_cruise_rpm_limit(self):
    for rpm, allowed in ((0, True), (2000, True), (4000, True), (4001, False)):
      values = {"Cruise_RPM": rpm}
      msg = self.packer.make_can_msg_safety("ES_Status", 0, values)
      self.assertEqual(allowed, self._tx(msg), rpm)

  @staticmethod
  def _brake_type_msg(bus, pedal):
    dat = bytearray(7)
    dat[5] = int(pedal) << 6  # Brake_Pedal_On : 46|1
    return libsafety_py.make_CANPacket(0xD3, bus, bytes(dat))

  @staticmethod
  def _throttle_raw_msg(bus, pedal):
    return libsafety_py.make_CANPacket(0x140, bus, bytes([pedal, 0, 0, 0, 0, 0, 0, 0]))

  def test_brake_pedal_spoof_blocked(self):
    # stop-and-go's Brake_Pedal spoof is replaced by the relay under long
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("Brake_Pedal", 2, {"Brake_Pedal": 1})))

  def test_brake_type_relay_pedal_must_match_car(self):
    for _ in range(10):
      self._rx(self._brake_type_msg(0, False))
    self.assertTrue(self._tx(self._brake_type_msg(2, False)))
    self.assertFalse(self._tx(self._brake_type_msg(2, True)))

    self._rx(self._brake_type_msg(0, True))
    self.assertTrue(self._tx(self._brake_type_msg(2, True)))
    # a release is allowed while the press is still in the history, and only that long
    for _ in range(9):
      self._rx(self._brake_type_msg(0, False))
      self.assertTrue(self._tx(self._brake_type_msg(2, True)))
    self._rx(self._brake_type_msg(0, False))
    self.assertFalse(self._tx(self._brake_type_msg(2, True)))

  def test_throttle_relay_pedal_must_match_car(self):
    for _ in range(10):
      self._rx(self._throttle_raw_msg(0, 0))
    self.assertTrue(self._tx(self._throttle_raw_msg(2, 0)))
    self.assertFalse(self._tx(self._throttle_raw_msg(2, 40)))
    self._rx(self._throttle_raw_msg(0, 40))
    self.assertTrue(self._tx(self._throttle_raw_msg(2, 40)))

  def test_brake_pressed_follows_brake_type_pedal(self):
    # Once Brake_Type is seen, brake_pressed follows its Brake_Pedal_On bit, so a 0xD1
    # single-frame blip (pedal byte 1, bit 46 up) does not register as pressed.
    self._rx(self._brake_type_msg(0, False))
    self._rx(self._user_brake_msg(1))
    self._rx(self._user_brake_msg(1))
    self.assertFalse(self.safety.get_brake_pressed_prev())

    self._rx(self._brake_type_msg(0, True))
    self._rx(self._user_brake_msg(0))
    self.assertTrue(self.safety.get_brake_pressed_prev())

  def test_throttle_relay_gas_tap(self):
    for _ in range(10):
      self._rx(self._throttle_raw_msg(0, 0))
    for engaged in (False, True):
      for speed, allowed in ((0.0, engaged), (1.9, engaged), (2.5, False)):
        self.safety.set_controls_allowed(engaged)
        for _ in range(6):
          self._rx(self._speed_msg(speed * 3.6 / 0.0592))
        self.assertEqual(allowed, self._tx(self._throttle_raw_msg(2, 5)), (engaged, speed))
      # never anything but the tap
      self.assertFalse(self._tx(self._throttle_raw_msg(2, 6)))

  def test_long_messages_not_allowed_on_camera_bus(self):
    for addr in (0x160, 0x161, 0x162, 0x325, 0x22A):
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(addr, 2, bytes(8))), hex(addr))

  def test_es_static_1_allowed_on_main_bus(self):
    # Healthy stock layout: [counter, counter+0x40, 0xc0, 0...]
    dat = bytes([0x05, 0x45, 0xc0, 0, 0, 0, 0, 0])
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x325, 0, dat)))


class TestSubaruPreglobalForesterLongStopAndGoSafety(TestSubaruPreglobalForesterLongSafety):
  """Long with stop-and-go on (current_safety_param_sp == 1): the relay config is the same."""

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(1)
    self.safety.set_safety_hooks(CarParams.SafetyModel.subaruPreglobal, self.FLAGS)
    self.safety.init_tests()


if __name__ == "__main__":
  unittest.main()
