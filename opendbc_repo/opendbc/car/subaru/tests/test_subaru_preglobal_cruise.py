from collections import defaultdict
from unittest.mock import patch

import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.subaru.carcontroller import CANCEL_HOLDOFF_FRAMES
from opendbc.car.subaru.values import CAR

MAIN = 1
SET_SHALLOW = 2


def make_ci(car, alpha_long=False):
  CarInterface = interfaces[car]
  CP = CarInterface.get_params(car, {0: {}}, [], alpha_long=alpha_long, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, car, {0: {}}, [], alpha_long=alpha_long, is_release_sp=False, docs=False)
  return CarInterface(CP, CP_SP)


def run_frames(ci, frames, cruise_enabled=True, cancel=False, driver_button=0, available=True,
               standstill=False, signal2=0, long_active=False):
  """Run the controller for `frames` frames, return the Cruise_Button sent at each 20 Hz slot."""
  sent = []

  def fake_es_distance(packer, cruise_button, *args, **kwargs):
    sent.append(cruise_button)
    return (0, b"", 0)

  ci.CS.out = structs.CarState()
  ci.CS.out.cruiseState.enabled = cruise_enabled
  ci.CS.out.cruiseState.available = available
  ci.CS.out.standstill = standstill
  ci.CS.ready = True
  ci.CS.cruise_button = driver_button
  ci.CS.es_distance_msg = defaultdict(int, {"Signal2": signal2})

  CC = structs.CarControl()
  CC.longActive = long_active
  CC.cruiseControl.cancel = cancel
  CC_SP = structs.CarControlSP()
  CC = CC.as_reader()
  with patch("opendbc.car.subaru.carcontroller.subarucan.create_preglobal_es_distance", fake_es_distance):
    for _ in range(frames):
      ci.apply(CC, CC_SP, 0)
  return sent


def forced_flag(long_active, cruise_enabled, brake_pressed):
  """Return the `active` argument passed to ES_Brake / ES_Status for one 20 Hz slot."""
  ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL, alpha_long=True)
  seen = {}

  def fake(name):
    def f(packer, msg, active, *args, **kwargs):
      seen[name] = active
      return (0, b"", 0)
    return f

  ci.CS.out = structs.CarState()
  ci.CS.out.cruiseState.enabled = cruise_enabled
  ci.CS.out.cruiseState.available = True
  ci.CS.out.brakePressed = brake_pressed
  ci.CS.ready = True
  ci.CS.cruise_button = 0
  ci.CS.es_distance_msg = defaultdict(int)
  ci.CS.es_brake_msg = defaultdict(int)
  ci.CS.es_status_msg = defaultdict(int)

  CC = structs.CarControl()
  CC.longActive = long_active
  CC = CC.as_reader()
  base = "opendbc.car.subaru.carcontroller.subarucan."
  with patch(base + "create_preglobal_es_distance", lambda *a, **k: (0, b"", 0)), \
       patch(base + "create_preglobal_es_brake", fake("brake")), \
       patch(base + "create_preglobal_es_status", fake("status")):
    for _ in range(10):
      ci.apply(CC, structs.CarControlSP(), 0)
  assert seen["brake"] == seen["status"]
  return seen["brake"]


class TestSubaruPreglobalForcedCruiseFlag:
  def test_forced_while_long_active_and_cruise_on(self):
    assert forced_flag(long_active=True, cruise_enabled=True, brake_pressed=False)

  def test_not_forced_when_long_inactive(self):
    assert not forced_flag(long_active=False, cruise_enabled=True, brake_pressed=False)

  def test_not_forced_after_car_cruise_drops(self):
    assert not forced_flag(long_active=True, cruise_enabled=False, brake_pressed=False)

  def test_not_forced_while_braking(self):
    assert not forced_flag(long_active=True, cruise_enabled=True, brake_pressed=True)


class TestSubaruPreglobalCruise:
  def test_cancel_held_off_right_after_engage(self):
    # Driver just pressed SET/RES: cruise is on but openpilot has not enabled yet, so
    # controlsd asks for a cancel. It must not be sent inside the holdoff.
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL)
    sent = run_frames(ci, CANCEL_HOLDOFF_FRAMES - 5, cancel=True)
    assert MAIN not in sent

  def test_cancel_sent_after_holdoff(self):
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL)
    sent = run_frames(ci, CANCEL_HOLDOFF_FRAMES + 10, cancel=True)
    assert MAIN in sent

  def test_cancel_when_cruise_not_just_engaged(self):
    # Cruise rises, openpilot does not enable, cancel eventually goes out once.
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL)
    run_frames(ci, 3, cruise_enabled=False)
    sent = run_frames(ci, 60, cancel=True)
    assert sent.count(MAIN) >= 1

  def test_driver_main_hold_passes_through_on_forester(self):
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL)
    sent = run_frames(ci, 40, cruise_enabled=False, driver_button=MAIN)
    assert sent and all(b == MAIN for b in sent)

  def test_eyesight_standstill_timeout_main_suppressed(self):
    # Route 00000049: hands off at a standstill, EyeSight synthesises a Main
    # press (Signal2=3) ~26 s after stopping. Forwarding it cancels cruise,
    # so the synthetic press is dropped while openpilot holds the stop.
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL)
    sent = run_frames(ci, 5, driver_button=MAIN, standstill=True, signal2=3, long_active=True)
    assert sent and all(b == 0 for b in sent)

  def test_main_press_passes_when_moving(self):
    # A real Main press while moving never carries the timeout signature.
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL)
    sent = run_frames(ci, 5, driver_button=MAIN, signal2=3, long_active=True)
    assert sent and all(b == MAIN for b in sent)

  def test_main_press_at_standstill_without_timeout_signature_passes(self):
    # Standstill Main with Signal2 still at its engaged value is the
    # driver's own press, not EyeSight's timeout, and passes through.
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL)
    sent = run_frames(ci, 5, driver_button=MAIN, standstill=True, signal2=1, long_active=True)
    assert sent and all(b == MAIN for b in sent)

  def test_mocked_cancel_at_standstill_passes(self):
    # Openpilot's own cancel (mocked) must never be suppressed.
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL)
    sent = run_frames(ci, CANCEL_HOLDOFF_FRAMES + 10, cancel=True, standstill=True, signal2=3, long_active=True)
    assert MAIN in sent

  def test_mocked_cancel_is_still_unstuck(self):
    # Our own cancel must not become a hold, or the car clears the set speed.
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL)
    run_frames(ci, CANCEL_HOLDOFF_FRAMES, cancel=True)
    sent = run_frames(ci, 60, cancel=True)
    assert MAIN in sent
    assert not any(a == MAIN and b == MAIN for a, b in zip(sent, sent[1:], strict=False))

  def test_other_preglobal_platforms_unchanged(self):
    # Outback / Legacy keep the old behaviour: no cancel holdoff, repeated presses unstuck.
    ci = make_ci(CAR.SUBARU_OUTBACK_PREGLOBAL)
    sent = run_frames(ci, 3, cancel=True)
    assert sent[0] == MAIN
    ci = make_ci(CAR.SUBARU_OUTBACK_PREGLOBAL)
    sent = run_frames(ci, 60, cruise_enabled=False, driver_button=MAIN)
    assert not any(a == MAIN and b == MAIN for a, b in zip(sent, sent[1:], strict=False))


class TestSubaruPreglobalEyesightFaultMask:
  """Keep EyeSight's fault state off the car bus while openpilot long is enabled."""

  def test_dashstatus_masks_not_ready_and_keeps_cruise_on(self):
    from opendbc.car.subaru import subarucan

    # Not_Ready_Startup=3 (bits 4-5), Cruise_On=0, unnamed fault bit 36 set, plus LKAS_Button and hands-on set
    raw = bytearray(8)
    raw[0] |= 0x3 << 4
    raw[2] &= ~0x1
    raw[4] |= (1 << 2) | (1 << 3) | (1 << 4) | (1 << 6)

    addr, dat, bus = subarucan.create_preglobal_es_dashstatus(bytes(raw), mask_eyesight_fault=True)
    assert addr == 0x163
    assert bus == 0
    assert (dat[0] >> 4) & 0x3 == 0
    assert dat[2] & 0x1 == 1
    assert dat[4] & ((1 << 2) | (1 << 3) | (1 << 4) | (1 << 6)) == 0

  def test_dashstatus_without_mask_preserves_fault_bits(self):
    from opendbc.car.subaru import subarucan

    raw = bytearray(8)
    raw[0] |= 0x3 << 4
    raw[4] |= 1 << 4
    # Cruise_On already 0
    addr, dat, bus = subarucan.create_preglobal_es_dashstatus(bytes(raw), mask_eyesight_fault=False)
    assert (dat[0] >> 4) & 0x3 == 3
    assert dat[2] & 0x1 == 0
    assert dat[4] & (1 << 4) == (1 << 4)

  def test_es_distance_signal2_masked_when_throttle_given(self):
    from opendbc.can import CANPacker, CANParser
    from opendbc.car import Bus
    from opendbc.car.subaru import subarucan
    from opendbc.car.subaru.values import DBC

    packer = CANPacker(DBC[CAR.SUBARU_FORESTER_PREGLOBAL][Bus.pt])

    def roundtrip(signal2, cruise_throttle, brake_active=False, low_speed_mode=False):
      msg = defaultdict(int)
      msg["Signal2"] = signal2
      msg["Cruise_Fault"] = 1
      addr, dat, bus = subarucan.create_preglobal_es_distance(packer, 0, msg, cruise_throttle=cruise_throttle,
                                                              brake_active=brake_active, low_speed_mode=low_speed_mode)
      parser = CANParser(DBC[CAR.SUBARU_FORESTER_PREGLOBAL][Bus.pt], [("ES_Distance", 0)], bus)
      parser.update([(1, [(addr, dat, bus)])])
      return parser.vl["ES_Distance"]["Signal2"], parser.vl["ES_Distance"]["Cruise_Fault"]

    # Signal2 follows speed mode only: braking at speed (routes 00000040/41) must stay 0
    assert roundtrip(2, 900) == (0, 0)
    assert roundtrip(3, 808, brake_active=True) == (0, 0)
    assert roundtrip(0, 808, brake_active=True, low_speed_mode=True) == (1, 0)
    assert roundtrip(0, 1500, low_speed_mode=True) == (1, 0)
    # Without a throttle spoof the stock value passes through untouched
    assert roundtrip(2, None) == (2, 1)

  def test_es_distance_car_follow_tracks_lead(self):
    from opendbc.can import CANPacker, CANParser
    from opendbc.car import Bus
    from opendbc.car.subaru import subarucan
    from opendbc.car.subaru.values import DBC

    packer = CANPacker(DBC[CAR.SUBARU_FORESTER_PREGLOBAL][Bus.pt])

    def roundtrip(car_follow, brake_active, lead_visible):
      msg = defaultdict(int)
      msg["Car_Follow"] = car_follow
      addr, dat, bus = subarucan.create_preglobal_es_distance(packer, 0, msg, cruise_throttle=808, brake_active=brake_active,
                                                              lead_visible=lead_visible)
      parser = CANParser(DBC[CAR.SUBARU_FORESTER_PREGLOBAL][Bus.pt], [("ES_Distance", 0)], bus)
      parser.update([(1, [(addr, dat, bus)])])
      return parser.vl["ES_Distance"]["Car_Follow"]

    # Braking alone never claims following; only openpilot's lead does
    assert roundtrip(0, True, False) == 0
    assert roundtrip(1, False, False) == 0
    assert roundtrip(0, False, True) == 1

  def test_es_distance_signal1_held_at_stock_engaged_value(self):
    from opendbc.can import CANPacker, CANParser
    from opendbc.car import Bus
    from opendbc.car.subaru import subarucan
    from opendbc.car.subaru.values import DBC

    packer = CANPacker(DBC[CAR.SUBARU_FORESTER_PREGLOBAL][Bus.pt])
    # EyeSight cycles Signal1 2/3 under our fiction; copying that pulses throttle authority.
    # With a throttle spoof it is held at the stock engaged value, otherwise passed through.
    for throttle, expected in ((1500, 2), (808, 2), (None, 3)):
      msg = defaultdict(int, {"Signal1": 3})
      addr, dat, bus = subarucan.create_preglobal_es_distance(packer, 0, msg, cruise_throttle=throttle)
      parser = CANParser(DBC[CAR.SUBARU_FORESTER_PREGLOBAL][Bus.pt], [("ES_Distance", 0)], bus)
      parser.update([(1, [(addr, dat, bus)])])
      assert parser.vl["ES_Distance"]["Signal1"] == expected, throttle

  def test_signal2_speed_mode_hysteresis(self):
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL, alpha_long=True)
    seen = []

    def fake_distance(packer, cruise_button, msg, cruise_throttle=None, brake_active=None, low_speed_mode=False, lead_visible=False):
      seen.append(low_speed_mode)
      return (0, b"", 0)

    ci.CS.out = structs.CarState()
    ci.CS.out.cruiseState.enabled = True
    ci.CS.out.cruiseState.available = True
    ci.CS.ready = True
    ci.CS.cruise_button = 0
    ci.CS.es_distance_msg = defaultdict(int)
    ci.CS.es_brake_msg = defaultdict(int)
    ci.CS.es_status_msg = defaultdict(int)
    ci.CS.es_dashstatus_raw = bytes(8)
    ci.CS.es_22a_raw = bytes(8)
    CC = structs.CarControl()
    CC.longActive = True
    CC = CC.as_reader()
    base = "opendbc.car.subaru.carcontroller.subarucan."
    with patch(base + "create_preglobal_es_distance", fake_distance), \
         patch(base + "create_preglobal_es_brake", lambda *a, **k: (0, b"", 0)), \
         patch(base + "create_preglobal_es_status", lambda *a, **k: (0, b"", 0)), \
         patch(base + "create_preglobal_es_dashstatus", lambda *a, **k: (0x163, b"\0" * 8, 0)), \
         patch(base + "create_preglobal_es_static_1", lambda *a, **k: (0x325, b"\0" * 8, 0)), \
         patch(base + "create_preglobal_es_22a", lambda *a, **k: (0x22A, b"\0" * 8, 0)):
      for v in (20.0, 11.5, 11.3, 11.5, 11.6, 11.5):
        ci.CS.out.vEgo = v
        for _ in range(5):
          ci.apply(CC, structs.CarControlSP(), 0)
    assert seen == [False, False, True, True, False, False]

  def test_es_static_1_healthy_layout(self):
    from opendbc.car.subaru import subarucan

    addr, dat, bus = subarucan.create_preglobal_es_static_1(5)
    assert addr == 0x325
    assert bus == 0
    assert dat == bytes([0x05, 0x45, 0xC0, 0, 0, 0, 0, 0])

    _, dat15, _ = subarucan.create_preglobal_es_static_1(15)
    assert dat15 == bytes([0x0F, 0x4F, 0xC0, 0, 0, 0, 0, 0])
    _, dat16, _ = subarucan.create_preglobal_es_static_1(16)
    assert dat16[0] == 0x00 and dat16[1] == 0x40

  def test_controller_sends_static_1_when_long_enabled(self):
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL, alpha_long=True)
    sent = []

    def capture_static(counter):
      sent.append(counter)
      return (0x325, b"\0" * 8, 0)

    ci.CS.out = structs.CarState()
    ci.CS.out.cruiseState.enabled = True
    ci.CS.out.cruiseState.available = True
    ci.CS.ready = True
    ci.CS.cruise_button = 0
    ci.CS.es_distance_msg = defaultdict(int)
    ci.CS.es_brake_msg = defaultdict(int)
    ci.CS.es_status_msg = defaultdict(int)
    ci.CS.es_dashstatus_raw = bytes(8)

    CC = structs.CarControl()
    CC.longActive = True
    CC = CC.as_reader()
    base = "opendbc.car.subaru.carcontroller.subarucan."
    with patch(base + "create_preglobal_es_distance", lambda *a, **k: (0, b"", 0)), \
         patch(base + "create_preglobal_es_brake", lambda *a, **k: (0, b"", 0)), \
         patch(base + "create_preglobal_es_status", lambda *a, **k: (0, b"", 0)), \
         patch(base + "create_preglobal_es_dashstatus", lambda *a, **k: (0x163, b"\0" * 8, 0)), \
         patch(base + "create_preglobal_es_static_1", capture_static):
      for _ in range(20):
        ci.apply(CC, structs.CarControlSP(), 0)
    assert sent == [0, 1]


class TestSubaruPreglobalBrakeConsistency:
  """ES_Status.Brake must mirror the brake we apply, like stock (Brake=1 iff brake pressure > 0)."""

  def _es_status_brake(self, msg_brake, brake_active):
    from collections import defaultdict as dd

    from opendbc.can import CANPacker, CANParser
    from opendbc.car.subaru import subarucan
    from opendbc.car.subaru.values import DBC

    packer = CANPacker(DBC[CAR.SUBARU_FORESTER_PREGLOBAL][1]) if 1 in DBC[CAR.SUBARU_FORESTER_PREGLOBAL] else None
    if packer is None:
      from opendbc.car import Bus
      packer = CANPacker(DBC[CAR.SUBARU_FORESTER_PREGLOBAL][Bus.pt])
    msg = dd(int)
    msg["Brake"] = msg_brake
    addr, dat, bus = subarucan.create_preglobal_es_status(packer, msg, False, 1200, brake_active=brake_active)
    parser = CANParser(DBC[CAR.SUBARU_FORESTER_PREGLOBAL][Bus.pt], [("ES_Status", 0)], bus)
    parser.update([(1, [(addr, dat, bus)])])
    return parser.vl["ES_Status"]["Brake"]

  def test_brake_bit_set_while_we_brake(self):
    assert self._es_status_brake(msg_brake=0, brake_active=True) == 1

  def test_brake_bit_clear_when_we_do_not_brake(self):
    assert self._es_status_brake(msg_brake=1, brake_active=False) == 0

  def test_es_22a_counters_continue_and_payload_preserved(self):
    from opendbc.car.subaru import subarucan

    raw = bytes([0x2D, 0x2F, 0x1C, 0x00, 0x80, 0xFF, 0x7F, 0x00])
    addr, dat, bus = subarucan.create_preglobal_es_22a(raw, 0x10)
    assert addr == 0x22A
    assert bus == 0
    assert dat[0] == 0x10 and dat[1] == 0x12
    assert dat[2:] == raw[2:]

  def test_es_22a_default_payload_without_raw(self):
    from opendbc.car.subaru import subarucan

    addr, dat, bus = subarucan.create_preglobal_es_22a(b"", 3)
    assert dat == bytes([3, 5, 0, 0, 0x80, 0xFF, 0x7F, 0])

  def test_controller_sends_es_22a_and_mirrors_brake(self):
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL, alpha_long=True)
    counters = []
    brake_seen = {}

    def fake_status(packer, msg, active, cruise_rpm, brake_active=False):
      brake_seen["v"] = brake_active
      return (0, b"", 0)

    ci.CS.out = structs.CarState()
    ci.CS.out.cruiseState.enabled = True
    ci.CS.out.cruiseState.available = True
    ci.CS.ready = True
    ci.CS.cruise_button = 0
    ci.CS.es_distance_msg = defaultdict(int)
    ci.CS.es_brake_msg = defaultdict(int)
    ci.CS.es_status_msg = defaultdict(int)
    ci.CS.es_dashstatus_raw = bytes(8)
    ci.CS.es_22a_raw = bytes([5, 7, 0x1C, 0, 0x80, 0xFF, 0x7F, 0])

    CC = structs.CarControl()
    CC.longActive = True
    CC.actuators.accel = -2.0
    CC = CC.as_reader()
    base = "opendbc.car.subaru.carcontroller.subarucan."
    with patch(base + "create_preglobal_es_distance", lambda *a, **k: (0, b"", 0)), \
         patch(base + "create_preglobal_es_brake", lambda *a, **k: (0, b"", 0)), \
         patch(base + "create_preglobal_es_status", fake_status), \
         patch(base + "create_preglobal_es_dashstatus", lambda *a, **k: (0x163, b"\0" * 8, 0)), \
         patch(base + "create_preglobal_es_static_1", lambda *a, **k: (0x325, b"\0" * 8, 0)), \
         patch(base + "create_preglobal_es_22a", lambda raw, c: (counters.append(c), (0x22A, b"\0" * 8, 0))[1]):
      for _ in range(20):
        ci.apply(CC, structs.CarControlSP(), 0)
    assert counters == [5, 6]
    assert brake_seen["v"] is True

  @staticmethod
  def long_cmd_at(v_ego, accel, pitch=0.0, standstill=False):
    """Settled (brake pressure, throttle, rpm) for a steady request."""
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL, alpha_long=True)
    seen = {}

    def fake_brake(packer, msg, active, brake_value):
      seen["brake"] = brake_value
      return (0, b"", 0)

    def fake_distance(packer, cruise_button, msg, cruise_throttle=None, *a, **k):
      seen["throttle"] = cruise_throttle
      return (0, b"", 0)

    def fake_status(packer, msg, active, cruise_rpm, brake_active=False):
      seen["rpm"] = cruise_rpm
      return (0, b"", 0)

    ci.CS.out = structs.CarState()
    ci.CS.out.cruiseState.enabled = True
    ci.CS.out.cruiseState.available = True
    ci.CS.out.vEgo = v_ego
    ci.CS.out.standstill = standstill
    ci.CS.ready = True
    ci.CS.cruise_button = 0
    ci.CS.es_distance_msg = defaultdict(int)
    ci.CS.es_brake_msg = defaultdict(int)
    ci.CS.es_status_msg = defaultdict(int)
    ci.CS.es_dashstatus_raw = bytes(8)
    ci.CS.es_22a_raw = bytes(8)

    CC = structs.CarControl()
    CC.longActive = True
    CC.actuators.accel = accel
    CC.orientationNED = [0.0, pitch, 0.0]
    CC = CC.as_reader()
    base = "opendbc.car.subaru.carcontroller.subarucan."
    with patch(base + "create_preglobal_es_distance", fake_distance), \
         patch(base + "create_preglobal_es_brake", fake_brake), \
         patch(base + "create_preglobal_es_status", fake_status), \
         patch(base + "create_preglobal_es_dashstatus", lambda *a, **k: (0x163, b"\0" * 8, 0)), \
         patch(base + "create_preglobal_es_static_1", lambda *a, **k: (0x325, b"\0" * 8, 0)), \
         patch(base + "create_preglobal_es_22a", lambda *a, **k: (0x22A, b"\0" * 8, 0)):
      for _ in range(500):  # past the onset ramp and the pitch filter
        ci.apply(CC, structs.CarControlSP(), 0)
    return seen["brake"], seen["throttle"], seen["rpm"]

  def test_no_low_speed_brake_pressure_boost(self):
    # Route 0000004a: the old x1.25 below 8 m/s overbraked a stop behind a lead by ~40%.
    # The law now credits only the closed-throttle decel, so pressure is the remainder,
    # not a flat 280, and it is not scaled up at low speed.
    low_brake, low_thr, _ = self.long_cmd_at(5.0, -2.0)
    hwy_brake, hwy_thr, _ = self.long_cmd_at(20.0, -2.0)
    assert low_thr == 808 and hwy_thr == 808
    assert low_brake > 200 and hwy_brake > 200
    assert low_brake != 350 and hwy_brake != 350

  def test_uphill_gentle_decel_is_drive_not_brake(self):
    # Route 0000004a: -0.45 on a ~4 deg climb was braked to a stop.
    flat_brake, _, _ = self.long_cmd_at(15.0, -0.45)
    up_brake, up_throttle, _ = self.long_cmd_at(15.0, -0.45, pitch=0.07)
    assert flat_brake > 0
    assert up_brake == 0
    assert up_throttle > 808

  def test_downhill_adds_brake(self):
    flat_brake, _, _ = self.long_cmd_at(15.0, -1.0)
    down_brake, _, _ = self.long_cmd_at(15.0, -1.0, pitch=-0.07)
    assert down_brake > flat_brake

  def test_grade_never_eases_standstill_hold(self):
    flat_brake, _, _ = self.long_cmd_at(0.0, -2.0, standstill=True)
    up_brake, _, _ = self.long_cmd_at(0.0, -2.0, pitch=0.15, standstill=True)
    down_brake, _, _ = self.long_cmd_at(0.0, -2.0, pitch=-0.07, standstill=True)
    assert up_brake == flat_brake
    assert down_brake > flat_brake

  def test_forester_long_closes_the_loop(self):
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL, alpha_long=True)
    assert ci.CP.longitudinalActuatorDelay == pytest.approx(0.6)
    assert list(ci.CP.longitudinalTuning.kiV) == pytest.approx([0.25, 0.25, 0.2])
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL)
    assert list(ci.CP.longitudinalTuning.kiV) == [0.0]

  def test_low_speed_throttle_hold_is_softer_than_highway(self):
    # Route 0000004c: flat 2500 hold launched at 2.9 m/s^2 off the line.
    _, low_thr, _ = self.long_cmd_at(1.0, 1.0)
    _, hwy_thr, _ = self.long_cmd_at(20.0, 1.0)
    assert low_thr < 2500
    assert hwy_thr > low_thr + 500

  def test_crawl_brake_floor_finishes_low_speed_stop(self):
    # Route 0000004c: at 1.2 m/s with gentle decel, mid-speed map gave too little brake.
    mid_brake, _, _ = self.long_cmd_at(5.0, -0.35)
    crawl_brake, crawl_thr, _ = self.long_cmd_at(0.8, -0.35)
    assert crawl_brake == 130
    assert crawl_brake > mid_brake
    assert crawl_thr == 808
    # Pull-away releases crawl floor
    go_brake, go_thr, _ = self.long_cmd_at(0.8, 0.5)
    assert go_brake == 0
    assert go_thr > 1800

  def test_cruise_rpm_computed_not_echoed(self):
    # Route 0000004c: EyeSight's Cruise_RPM sits at 3000+ at 45-50 mph under our
    # fiction; we send our own from the measured hold table instead.
    _, _, hwy_rpm = self.long_cmd_at(20.0, 0.0)
    _, _, low_rpm = self.long_cmd_at(10.0, 0.0)
    assert hwy_rpm == pytest.approx(1264, abs=30)
    assert low_rpm == pytest.approx(1095, abs=30)
    _, _, acc_rpm = self.long_cmd_at(20.0, 1.0)
    assert 1800 < acc_rpm < 2600

  def test_cruise_rpm_ignores_grade_and_caps_boost(self):
    # Route 0000004e seg3/seg11: steady uphill grade FF drove Cruise_RPM to 2158-3000+
    # while barely accelerating. RPM gain tracks planner accel only and caps above hold.
    _, _, flat_rpm = self.long_cmd_at(20.0, 0.0, pitch=0.0)
    _, _, climb_rpm = self.long_cmd_at(20.0, 0.0, pitch=0.06)
    assert climb_rpm == flat_rpm
    _, _, max_rpm = self.long_cmd_at(20.0, 2.0, pitch=0.0)
    assert max_rpm <= flat_rpm + 605

  def test_highway_climb_raises_rpm_with_grade(self):
    # Route 64: at 80 mph a ~0.27 m/s^2 climb sagged until Cruise_RPM rose about 165.
    # Grade throttle alone left RPM at the flat hold.
    _, _, flat_rpm = self.long_cmd_at(35.8, 0.0, pitch=0.0)
    _, _, climb_rpm = self.long_cmd_at(35.8, 0.0, pitch=0.028)
    assert climb_rpm > flat_rpm + 80
    assert climb_rpm <= flat_rpm + 600
    # 75 mph is inside the same fade.
    _, _, flat_75 = self.long_cmd_at(33.5, 0.0, pitch=0.0)
    _, _, climb_75 = self.long_cmd_at(33.5, 0.0, pitch=0.028)
    assert climb_75 > flat_75 + 80

  def test_standstill_resume_releases_crawl_floor_immediately(self):
    # Route 0000004e seg2/seg8/seg20: waiting for accel > 0.35 and the 0.39 s crawl-floor
    # ramp pinned the camera brake ~0.5 s after the planner asked to go.
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL, alpha_long=True)
    ci.CS.out = structs.CarState()
    ci.CS.out.cruiseState.enabled = True
    ci.CS.out.cruiseState.available = True
    ci.CS.out.vEgo = 0.0
    ci.CS.out.standstill = True
    ci.CS.ready = True
    ci.CS.cruise_button = 0
    ci.CS.es_distance_msg = defaultdict(int)
    ci.CS.es_brake_msg = defaultdict(int, {"Brake_Pressure": 300, "Cruise_Brake_Active": 1})
    ci.CS.es_status_msg = defaultdict(int)
    ci.CS.es_dashstatus_raw = bytes(8)
    ci.CS.es_22a_raw = bytes(8)
    seen = {}
    base = "opendbc.car.subaru.carcontroller.subarucan."
    with patch(base + "create_preglobal_es_distance", lambda p, cb, msg, ct=None, ba=None, **k: (seen.update(thr=ct), (0, b"", 0))[1]), \
         patch(base + "create_preglobal_es_brake", lambda p, msg, act, bv: (seen.update(brk=bv), (0, b"", 0))[1]), \
         patch(base + "create_preglobal_es_status", lambda *a, **k: (0, b"", 0)), \
         patch(base + "create_preglobal_es_dashstatus", lambda *a, **k: (0x163, b"\0" * 8, 0)), \
         patch(base + "create_preglobal_es_static_1", lambda *a, **k: (0x325, b"\0" * 8, 0)), \
         patch(base + "create_preglobal_es_22a", lambda *a, **k: (0x22A, b"\0" * 8, 0)):
      cc_stop = structs.CarControl()
      cc_stop.longActive = True
      cc_stop.actuators.accel = -2.0
      cc_stop = cc_stop.as_reader()
      for _ in range(50):
        ci.apply(cc_stop, structs.CarControlSP(), 0)
      assert seen["brk"] > 0

      cc_go = structs.CarControl()
      cc_go.longActive = True
      cc_go.actuators.accel = 0.15
      cc_go = cc_go.as_reader()
      # First 20 Hz step after planner asks to go releases brake and applies throttle immediately.
      for _ in range(5):
        ci.apply(cc_go, structs.CarControlSP(), 0)
      assert seen["brk"] == 0
      assert seen["thr"] > 808

  def test_brake_pressure_onset_ramps_like_stock(self):
    # Routes 00000040/41: a 0 -> 25 first frame preceded the ECU cancelling cruise.
    # Stock onsets start at 5-8 and never rise faster than ~550/s.
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL, alpha_long=True)
    sent = []

    def fake_brake(packer, msg, active, brake_value):
      sent.append(brake_value)
      return (0, b"", 0)

    ci.CS.out = structs.CarState()
    ci.CS.out.cruiseState.enabled = True
    ci.CS.out.cruiseState.available = True
    ci.CS.out.vEgo = 20.0
    ci.CS.ready = True
    ci.CS.cruise_button = 0
    ci.CS.es_distance_msg = defaultdict(int)
    ci.CS.es_brake_msg = defaultdict(int)
    ci.CS.es_status_msg = defaultdict(int)
    ci.CS.es_dashstatus_raw = bytes(8)
    ci.CS.es_22a_raw = bytes(8)
    CC = structs.CarControl()
    CC.longActive = True
    CC.actuators.accel = -3.5
    CC = CC.as_reader()
    base = "opendbc.car.subaru.carcontroller.subarucan."
    with patch(base + "create_preglobal_es_distance", lambda *a, **k: (0, b"", 0)), \
         patch(base + "create_preglobal_es_brake", fake_brake), \
         patch(base + "create_preglobal_es_status", lambda *a, **k: (0, b"", 0)), \
         patch(base + "create_preglobal_es_dashstatus", lambda *a, **k: (0x163, b"\0" * 8, 0)), \
         patch(base + "create_preglobal_es_static_1", lambda *a, **k: (0x325, b"\0" * 8, 0)), \
         patch(base + "create_preglobal_es_22a", lambda *a, **k: (0x22A, b"\0" * 8, 0)):
      for _ in range(200):
        ci.apply(CC, structs.CarControlSP(), 0)
    onset = next(b for b in sent if b > 0)
    assert onset <= 8
    assert all(b - a <= 25 for a, b in zip(sent, sent[1:]))
    # Full request, throttle shut: credit is the small closed-throttle term, so the
    # settled pressure is just under the 450 cap rather than the old uncredited 450.
    assert 400 < sent[-1] <= 450

  def test_gentle_follow_demand_claims_brake(self):
    # Route 0000003f: gentle-follow demand (~-0.35) dwelled with zero brake pressure
    # and the ECU cancelled cruise. The deadband replaces the -0.3 / 25-count floor:
    # a remainder above the deadband is a real brake, and a small request stays off.
    def fiction_at(accel):
      ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL, alpha_long=True)
      seen = {}

      def fake_distance(packer, cruise_button, msg, cruise_throttle=None, brake_active=None, **kwargs):
        seen["thr"] = cruise_throttle
        seen["brake"] = brake_active
        return (0, b"", 0)

      ci.CS.out = structs.CarState()
      ci.CS.out.cruiseState.enabled = True
      ci.CS.out.cruiseState.available = True
      ci.CS.out.vEgo = 20.0
      ci.CS.ready = True
      ci.CS.cruise_button = 0
      ci.CS.es_distance_msg = defaultdict(int)
      ci.CS.es_brake_msg = defaultdict(int)
      ci.CS.es_status_msg = defaultdict(int)
      ci.CS.es_dashstatus_raw = bytes(8)
      ci.CS.es_22a_raw = bytes(8)

      CC = structs.CarControl()
      CC.longActive = True
      CC.actuators.accel = accel
      CC = CC.as_reader()
      base = "opendbc.car.subaru.carcontroller.subarucan."
      with patch(base + "create_preglobal_es_distance", fake_distance), \
           patch(base + "create_preglobal_es_brake", lambda *a, **k: (0, b"", 0)), \
           patch(base + "create_preglobal_es_status", lambda *a, **k: (0, b"", 0)), \
           patch(base + "create_preglobal_es_dashstatus", lambda *a, **k: (0x163, b"\0" * 8, 0)), \
           patch(base + "create_preglobal_es_static_1", lambda *a, **k: (0x325, b"\0" * 8, 0)), \
           patch(base + "create_preglobal_es_22a", lambda *a, **k: (0x22A, b"\0" * 8, 0)):
        for _ in range(80):  # past the accel rate limit
          ci.apply(CC, structs.CarControlSP(), 0)
      return seen["thr"], seen["brake"]

    # Gentle follow at highway speed closes the throttle part way and brakes the remainder
    # once the remainder clears the 30-count deadband (-0.45 after crediting XT coastdown).
    thr, brake = fiction_at(-0.45)
    assert brake is True
    assert thr < 2460
    thr, brake = fiction_at(0.3)
    assert thr > 808 and brake is False

  def test_brake_deadband_hysteresis_replaces_floor(self):
    # A request whose remainder is under the engage deadband must not apply the old
    # 25-count floor, and throttle is not forced to 808 just because brake is off.
    brake, thr, _ = self.long_cmd_at(20.0, -0.05)
    assert brake == 0
    assert thr > 808

  def test_low_speed_accel_rate_is_tighter_than_highway(self):
    # TEST CONSTANT PG_ACCEL_RATE_LIMIT_LOW. One 20 Hz step from rest.
    def first_accel(v_ego):
      ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL, alpha_long=True)
      ci.CS.out = structs.CarState()
      ci.CS.out.cruiseState.enabled = True
      ci.CS.out.cruiseState.available = True
      ci.CS.out.vEgo = v_ego
      ci.CS.ready = True
      ci.CS.cruise_button = 0
      ci.CS.es_distance_msg = defaultdict(int)
      ci.CS.es_brake_msg = defaultdict(int)
      ci.CS.es_status_msg = defaultdict(int)
      ci.CS.es_dashstatus_raw = bytes(8)
      ci.CS.es_22a_raw = bytes(8)
      CC = structs.CarControl()
      CC.longActive = True
      CC.actuators.accel = 2.0
      CC = CC.as_reader()
      base = "opendbc.car.subaru.carcontroller.subarucan."
      with patch(base + "create_preglobal_es_distance", lambda *a, **k: (0, b"", 0)), \
           patch(base + "create_preglobal_es_brake", lambda *a, **k: (0, b"", 0)), \
           patch(base + "create_preglobal_es_status", lambda *a, **k: (0, b"", 0)), \
           patch(base + "create_preglobal_es_dashstatus", lambda *a, **k: (0x163, b"\0" * 8, 0)), \
           patch(base + "create_preglobal_es_static_1", lambda *a, **k: (0x325, b"\0" * 8, 0)), \
           patch(base + "create_preglobal_es_22a", lambda *a, **k: (0x22A, b"\0" * 8, 0)):
        ci.apply(CC, structs.CarControlSP(), 0)
      return ci.CC.pg_accel_last

    # Same +2.0 request, one 20 Hz frame from rest. Highway uses the 4.0 m/s^2/s
    # backstop; under 15 m/s the tighter test cap admits less.
    assert first_accel(8.0) == pytest.approx(1.75 * 0.05)
    assert first_accel(20.0) == pytest.approx(4.0 * 0.05)


# stock car frames from route 0000002f (odd parity, Brake_Cruise_On clear)
STOCK_BRAKE_TYPE = bytes.fromhex("8005c00f7823ef")
STOCK_THROTTLE = bytes.fromhex("0006e5050e0e2000")


def odd_parity(dat):
  return int.from_bytes(dat, "little").bit_count() % 2 == 1


class TestSubaruPreglobalCameraRelay:
  def test_brake_type_carries_camera_brake_bit_with_odd_parity(self):
    from opendbc.car.subaru import subarucan

    assert odd_parity(STOCK_BRAKE_TYPE)
    braking = bytearray(STOCK_BRAKE_TYPE)
    braking[5] |= 1 << 2
    braking[0] ^= 1 << 7
    for frame in (STOCK_BRAKE_TYPE, bytes(braking)):
      assert odd_parity(frame)
      pedal_on = bool(frame[5] & (1 << 6))
      for cam, lights in ((False, False), (True, False), (False, True), (True, True)):
        addr, dat, bus = subarucan.create_preglobal_brake_type(frame, cam, lights)
        assert (addr, bus, len(dat)) == (0xD3, 2, 7)
        assert bool(dat[5] & (1 << 2)) == cam
        # Brake_Light follows the camera's Cruise_Brake_Lights, unless the driver's pedal is down
        assert bool(dat[2] & (1 << 5)) == (lights or pedal_on)
        assert odd_parity(dat)
        # only Brake_Cruise_On, Brake_Light and the parity bit change
        diff = int.from_bytes(dat, "little") ^ int.from_bytes(frame, "little")
        assert diff & ~((1 << 42) | (1 << 21) | (1 << 7)) == 0

    # the driver's own pedal keeps the light on even when the camera is not braking
    pedal_frame = bytearray(STOCK_BRAKE_TYPE)
    pedal_frame[5] |= 1 << 6
    _, dat, _ = subarucan.create_preglobal_brake_type(bytes(pedal_frame), False, False)
    assert dat[2] & (1 << 5)
    assert not dat[5] & (1 << 2)
    assert odd_parity(dat)

  def test_throttle_gas_tap_only_with_pedal_up(self):
    from opendbc.car.subaru import subarucan

    assert subarucan.create_preglobal_throttle(STOCK_THROTTLE, 0) == (0x140, STOCK_THROTTLE, 2)
    _, dat, _ = subarucan.create_preglobal_throttle(STOCK_THROTTLE, 5)
    assert dat == bytes([5]) + STOCK_THROTTLE[1:]
    pressed = bytes([40]) + STOCK_THROTTLE[1:]
    assert subarucan.create_preglobal_throttle(pressed, 5)[1] == pressed

  def _setup(self, cam_brake_active=0, cam_brake=0, standstill=False):
    ci = make_ci(CAR.SUBARU_FORESTER_PREGLOBAL, alpha_long=True)
    ci.CS.out = structs.CarState()
    ci.CS.out.cruiseState.enabled = True
    ci.CS.out.cruiseState.available = True
    ci.CS.out.standstill = standstill
    ci.CS.ready = True
    ci.CS.cruise_button = 0
    ci.CS.es_distance_msg = defaultdict(int)
    ci.CS.es_brake_msg = defaultdict(int, {"Cruise_Brake_Active": cam_brake_active, "Brake_Pressure": cam_brake})
    ci.CS.es_status_msg = defaultdict(int)
    ci.CS.es_dashstatus_raw = bytes(8)
    ci.CS.es_22a_raw = bytes(8)
    return ci

  def test_controller_relays_each_car_frame_once_without_stop_and_go(self):
    ci = self._setup(cam_brake_active=1)
    CC = structs.CarControl()
    CC.longActive = True
    CC = CC.as_reader()

    ci.CS.brake_type_frames = [STOCK_BRAKE_TYPE, STOCK_BRAKE_TYPE]
    ci.CS.throttle_frames = [STOCK_THROTTLE]
    _, sends = ci.apply(CC, structs.CarControlSP(), 0)
    cam = [(addr, dat) for addr, dat, bus in sends if bus == 2]
    assert [addr for addr, _ in cam] == [0xD3, 0xD3, 0x140]
    assert all(dat[5] & (1 << 2) for addr, dat in cam if addr == 0xD3)
    assert all(addr != 0xD1 for addr, _, _ in sends)

    ci.CS.brake_type_frames = []
    ci.CS.throttle_frames = []
    _, sends = ci.apply(CC, structs.CarControlSP(), 0)
    assert not [addr for addr, _, bus in sends if bus == 2 and addr in (0xD3, 0x140)]

  def test_controller_never_brakes_less_than_camera_asks(self):
    for cam_active, cam_brake, expected in ((1, 200, 200), (0, 200, 0), (1, 600, 450)):
      ci = self._setup(cam_brake_active=cam_active, cam_brake=cam_brake)
      ci.CS.out.vEgo = 20.0
      seen = []
      CC = structs.CarControl()
      CC.longActive = True
      CC.actuators.accel = 0.0
      CC = CC.as_reader()
      base = "opendbc.car.subaru.carcontroller.subarucan."
      with patch(base + "create_preglobal_es_brake", lambda packer, msg, active, brake: seen.append(brake) or (0, b"", 0)):
        ci.apply(CC, structs.CarControlSP(), 0)
      assert seen == [expected], (cam_active, cam_brake)

  def test_gas_tap_releases_camera_standstill_hold(self):
    ci = self._setup(cam_brake_active=1, cam_brake=250, standstill=True)
    CC = structs.CarControl()
    CC.longActive = True
    CC.actuators.accel = 1.0
    CC = CC.as_reader()

    taps = []
    for _ in range(250):
      ci.CS.throttle_frames = [STOCK_THROTTLE]
      _, sends = ci.apply(CC, structs.CarControlSP(), 0)
      taps += [dat[0] for addr, dat, bus in sends if bus == 2 and addr == 0x140]
    # the hold is not mirrored while leaving it, so our brake is off and the tap runs for just under 2 s
    assert taps[:199] == [5] * 199
    assert taps[199:] == [0] * 51

  def test_no_gas_tap_while_braking_at_standstill(self):
    ci = self._setup(cam_brake_active=1, cam_brake=250, standstill=True)
    CC = structs.CarControl()
    CC.longActive = True
    CC.actuators.accel = -1.0
    CC = CC.as_reader()
    for _ in range(20):
      ci.CS.throttle_frames = [STOCK_THROTTLE]
      _, sends = ci.apply(CC, structs.CarControlSP(), 0)
      assert all(dat[0] == 0 for addr, dat, bus in sends if bus == 2 and addr == 0x140)

  def test_uphill_standstill_launch_keeps_grade_ff(self):
    ci_flat = self._setup(standstill=True)
    ci_hill = self._setup(standstill=True)
    ci_hill.CC.pg_pitch.x = 0.08  # ~4.6 deg uphill (~0.78 m/s^2 gravity)
    CC = structs.CarControl()
    CC.longActive = True
    CC.actuators.accel = 0.5
    CC.orientationNED = [0.0, 0.08, 0.0]
    CC_hill = CC.as_reader()
    CC_flat = structs.CarControl()
    CC_flat.longActive = True
    CC_flat.actuators.accel = 0.5
    CC_flat = CC_flat.as_reader()
    ci_flat.apply(CC_flat, structs.CarControlSP(), 0)
    ci_hill.apply(CC_hill, structs.CarControlSP(), 0)
    assert ci_hill.CC.pg_throttle_last > ci_flat.CC.pg_throttle_last + 200

