from dataclasses import dataclass, field
from enum import Enum, IntFlag

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, uds
from opendbc.car.structs import CarParams
from opendbc.car.docs_definitions import CarFootnote, CarHarness, CarDocs, CarParts, Column
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries, p16

Ecu = CarParams.Ecu


class CarControllerParams:
  def __init__(self, CP):
    self.STEER_STEP = 2                # how often we update the steer cmd
    self.STEER_DELTA_UP = 50           # torque increase per refresh, 0.8s to max
    self.STEER_DELTA_DOWN = 70         # torque decrease per refresh
    self.STEER_DRIVER_ALLOWANCE = 60   # allowed driver torque before start limiting
    self.STEER_DRIVER_MULTIPLIER = 50  # weight driver torque heavily
    self.STEER_DRIVER_FACTOR = 1       # from dbc

    if CP.flags & SubaruFlags.GLOBAL_GEN2:
      self.STEER_MAX = 1500
      self.STEER_DELTA_UP = 35
      self.STEER_DELTA_DOWN = 50
    elif CP.carFingerprint == CAR.SUBARU_IMPREZA_2020:
      self.STEER_DELTA_UP = 35
      self.STEER_MAX = 1439
    else:
      self.STEER_MAX = 2047

    if CP.carFingerprint == CAR.SUBARU_FORESTER_PREGLOBAL:
      # Pre-global panda uses 75 / 10 on every fork. With 60 / 50, the torque sensor reading
      # from openpilot's own push at the start of a turn cut torque to zero. Must stay at or
      # above the panda's cap: opendbc/safety/modes/subaru_preglobal.h
      self.STEER_DRIVER_ALLOWANCE = 75
      self.STEER_DRIVER_MULTIPLIER = 10

  THROTTLE_MIN = 808
  THROTTLE_MAX = 3400

  THROTTLE_INACTIVE     = 1818   # corresponds to zero acceleration
  THROTTLE_ENGINE_BRAKE = 808    # while braking, eyesight sets throttle to this, probably for engine braking

  BRAKE_MIN = 0
  BRAKE_MAX = 600                # about -3.5m/s2 from testing

  RPM_MIN = 0
  RPM_MAX = 3600

  RPM_INACTIVE = 600             # a good base rpm for zero acceleration

  THROTTLE_LOOKUP_BP = [0, 2]
  THROTTLE_LOOKUP_V = [THROTTLE_INACTIVE, THROTTLE_MAX]

  RPM_LOOKUP_BP = [0, 2]
  RPM_LOOKUP_V = [RPM_INACTIVE, RPM_MAX]

  BRAKE_LOOKUP_BP = [-3.5, 0]
  BRAKE_LOOKUP_V = [BRAKE_MAX, BRAKE_MIN]

  # Pre-global Forester EyeSight. 808 is no power.
  # Speed-dependent throttle hold and gain. Base tables from stock Forester ACC
  # measurements (mpurnell1, 2021 2.5 NA); the >=20 m/s hold points are blended
  # toward this car's own FA20DIT measurements from the stock route 0000002f
  # (e.g. 2361 counts at 29 m/s vs 2765 NA). RPM hold measured within ~150 of the
  # NA table everywhere, so it is kept. A flat 2500 hold over-commanded ~680 counts
  # at low speed (route 0000004c launched at 2.9 m/s^2 on a 1.0 m/s^2 request,
  # winding ki negative and causing a sag).
  PG_THROTTLE_INACTIVE = 808
  PG_THROTTLE_MAX = 4000
  PG_BRAKE_MAX = 450
  PG_THROTTLE_HOLD_BP = [0.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 26.0, 28.0, 30.0, 32.0, 34.0, 36.0, 38.0]
  PG_THROTTLE_HOLD_V = [1818, 1876, 2020, 2100, 2220, 2350, 2430, 2460, 2490, 2540, 2600, 2620, 2680, 2850, 3000, 3100, 3150]
  PG_THROTTLE_GAIN_BP = [3.0, 5.5, 8.0, 11.0, 15.5, 21.5]
  # Calibrated +10-25% in 5.5-21.5 m/s bands from 73 segs of routes 4e/52/53/54
  # (achieved/requested accel ratios were 0.95@3.0, 0.82@5.5, 0.75@8.0, 0.68@11.0,
  # 0.64@15.5, 0.53@18.5-25, 0.77@25+ m/s).
  PG_THROTTLE_GAIN_V = [480, 675, 720, 1030, 810, 940]
  # Decel magnitude (m/s^2) at which Cruise_Throttle reaches 808. Camera behavior.
  # Stock 0000002f: below 8 m/s EyeSight ACC is not engaged, so that band keeps the
  # global starting shape (closed by ~0.15). From 15 m/s up, median throttle on that
  # route is already 808 by about -0.5 to -0.7. Not an engine-table fit.
  PG_THROTTLE_DECEL_FLOOR_BP = [5.0, 8.0, 11.0, 15.0, 20.0]
  PG_THROTTLE_DECEL_FLOOR_V = [0.15, 0.25, 0.40, 0.70, 0.70]
  # Closed-throttle decel credit. NOT the 2021 NA Forester coastdown. No XT coastdown
  # yet (both pedals up, cruise off, grade removed). A shut-throttle 2.0 turbo is in
  # the Ascent 2.4T range, about -0.05 to -0.25; over-crediting skips brake the turbo
  # never produces. Placeholder until that coastdown exists.
  # Measured FA20DIT + TR690 closed-throttle coastdown (median raw aEgo across 81
  # segments of routes 0000004c/4d/4e/52, ~18k samples: +0.08 at 1 m/s, +0.01 at 3,
  # -0.08 at 5, -0.19..-0.30 at 7-9, -0.30..-0.32 at 12-20 m/s).
  PG_THR_DECEL_BP = [0.0, 1.0, 3.0, 5.0, 7.0, 9.0, 12.0, 16.0, 20.0, 24.0, 28.0]
  PG_THR_DECEL_V = [0.25, 0.10, 0.0, -0.08, -0.18, -0.24, -0.30, -0.31, -0.31, -0.33, -0.35]
  # Near a stop the hold table drives against the crawl brake. Cut the throttle while
  # a decel is latched, ramped out by 3 m/s.
  PG_THR_DECEL_CUT_BP = [1.0, 3.0]
  PG_THR_DECEL_CUT_V = [0.0, 1.0]
  # Replaces the -0.3 / 25-count floor. Engage above 30, release below 12, so a demand
  # parked on one threshold does not toggle the brake and the brake lights.
  PG_BRAKE_DEADBAND = 30
  PG_BRAKE_DEADBAND_RELEASE = 12
  # Cruise_RPM is the other half of the throttle pair (CVT ratio request): compute it
  # from the same measured tables instead of echoing EyeSight's, which sits at 3000+
  # at 45-50 mph under our fiction (route 0000004c steady-state median 3068) and spins
  # the engine up on flat road.
  PG_RPM_HOLD_BP = [0.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0, 26.0, 28.0, 30.0, 32.0, 34.0, 36.0, 38.0]
  PG_RPM_HOLD_V = [600, 1066, 1095, 1116, 1152, 1169, 1193, 1264, 1334, 1456, 1611, 1677, 1788, 1982, 2156, 2326, 2452]
  PG_RPM_GAIN_BP = [3.0, 5.5, 8.0, 11.0, 15.5, 21.5]
  PG_RPM_GAIN_V = [210, 330, 450, 650, 1150, 1350]
  PG_RPM_GAIN_DOWN = 100
  PG_RPM_BOOST_MAX = 600  # cap positive offset above hold; XT makes torque on boost, not revs
  # Route 64: at 80 mph a 0.27 m/s^2 climb held only after Cruise_RPM rose ~165.
  # Grade throttle alone left RPM at hold, and speed sagged ~1.7 mph until the
  # integrator raised RPM. Fade in above 30 m/s so the old low-speed CVT spin stays fixed.
  PG_RPM_GRADE_BP = [30.0, 33.0]  # m/s
  PG_RPM_GRADE_V = [0.0, 750.0]  # rpm counts per m/s^2 of uphill grade
  PG_RPM_RATE_UP = 2000.0  # counts/s
  PG_RPM_RATE_DOWN = 400.0
  PG_RPM_MIN = 600
  PG_RPM_MAX = 4000
  # Continuous to zero. The old map stayed at 0 until -0.4 and then jumped.
  PG_BRAKE_LOOKUP_BP = [-3.5, -2.5, -2.0, -1.0, 0.0]
  PG_BRAKE_LOOKUP_V = [PG_BRAKE_MAX, 360, 280, 130, 0]
  # Below walking pace, torque-converter creep overpowers the mid-speed brake map (route 0000004c
  # crept at 1.2 m/s with 24 counts). Floor the brake while decelerating, ramped by speed and time.
  PG_CRAWL_BRAKE_BP = [0.8, 1.5]  # m/s
  PG_CRAWL_BRAKE_V = [130.0, 0.0]
  PG_CRAWL_BRAKE_RATE = 130.0 / 0.39  # counts/s
  PG_DECEL_REQ_ON = -0.05  # m/s^2
  PG_DECEL_REQ_OFF = 0.35  # m/s^2
  PG_STANDSTILL_RELEASE_ACCEL = 0.05  # m/s^2; release standstill hold as soon as planner asks to go


class SubaruSafetyFlags(IntFlag):
  GEN2 = 1
  LONG = 2
  PREGLOBAL_REVERSED_DRIVER_TORQUE = 4
  PREGLOBAL_LKAS_BUTTON = 8  # Forester: whitelist cam ES_DashStatus for MADS button RX


class SubaruFlags(IntFlag):
  # Detected flags
  SEND_INFOTAINMENT = 1
  DISABLE_EYESIGHT = 2

  # Static flags
  GLOBAL_GEN2 = 4

  # Cars that temporarily fault when steering angle rate is greater than some threshold.
  # Appears to be all torque-based cars produced around 2019 - present
  STEER_RATE_LIMITED = 8
  PREGLOBAL = 16
  HYBRID = 32
  LKAS_ANGLE = 64


GLOBAL_ES_ADDR = 0x787
GEN2_ES_BUTTONS_DID = b'\x11\x30'


class CanBus:
  main = 0
  alt = 1
  camera = 2


class Footnote(Enum):
  GLOBAL = CarFootnote(
    "In the non-US market, openpilot requires the car to come equipped with EyeSight with Lane Keep Assistance.",
    Column.PACKAGE)
  EXP_LONG = CarFootnote(
    "Enabling longitudinal control (alpha) will disable all EyeSight functionality, including AEB, LDW, and RAB.",
    Column.LONGITUDINAL)


@dataclass
class SubaruCarDocs(CarDocs):
  package: str = "EyeSight Driver Assistance"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.subaru_a]))
  footnotes: list[Enum] = field(default_factory=lambda: [Footnote.GLOBAL])

  def init_make(self, CP: CarParams):
    if CP.alphaLongitudinalAvailable:
      self.footnotes.append(Footnote.EXP_LONG)


@dataclass
class SubaruPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'subaru_global_2017_generated'})

  def init(self):
    if self.flags & SubaruFlags.HYBRID:
      self.dbc_dict = {Bus.pt: 'subaru_global_2020_hybrid_generated'}


@dataclass
class SubaruGen2PlatformConfig(SubaruPlatformConfig):
  def init(self):
    super().init()
    self.flags |= SubaruFlags.GLOBAL_GEN2
    if not (self.flags & SubaruFlags.LKAS_ANGLE):
      self.flags |= SubaruFlags.STEER_RATE_LIMITED


class CAR(Platforms):
  # Global platform
  SUBARU_ASCENT = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Ascent 2019-21", "All")],
    CarSpecs(mass=2031, wheelbase=2.89, steerRatio=13.5),
  )
  SUBARU_OUTBACK = SubaruGen2PlatformConfig(
    [SubaruCarDocs("Subaru Outback 2020-22", "All", car_parts=CarParts.common([CarHarness.subaru_b]))],
    CarSpecs(mass=1568, wheelbase=2.67, steerRatio=17),
  )
  SUBARU_LEGACY = SubaruGen2PlatformConfig(
    [SubaruCarDocs("Subaru Legacy 2020-22", "All", car_parts=CarParts.common([CarHarness.subaru_b]))],
    SUBARU_OUTBACK.specs,
  )
  SUBARU_IMPREZA = SubaruPlatformConfig(
    [
      SubaruCarDocs("Subaru Impreza 2017-19"),
      SubaruCarDocs("Subaru Crosstrek 2018-19", video="https://youtu.be/Agww7oE1k-s?t=26"),
      SubaruCarDocs("Subaru XV 2018-19", video="https://youtu.be/Agww7oE1k-s?t=26"),
    ],
    CarSpecs(mass=1568, wheelbase=2.67, steerRatio=15),
  )
  SUBARU_IMPREZA_2020 = SubaruPlatformConfig(
    [
      SubaruCarDocs("Subaru Impreza 2020-22"),
      SubaruCarDocs("Subaru Crosstrek 2020-23"),
      SubaruCarDocs("Subaru XV 2020-21"),
    ],
    CarSpecs(mass=1480, wheelbase=2.67, steerRatio=17),
    flags=SubaruFlags.STEER_RATE_LIMITED,
  )
  # TODO: is there an XV and Impreza too?
  SUBARU_CROSSTREK_HYBRID = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Crosstrek Hybrid 2020", car_parts=CarParts.common([CarHarness.subaru_b]))],
    CarSpecs(mass=1668, wheelbase=2.67, steerRatio=17),
    flags=SubaruFlags.HYBRID,
  )
  SUBARU_FORESTER = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Forester 2019-21", "All")],
    CarSpecs(mass=1568, wheelbase=2.67, steerRatio=17),
    flags=SubaruFlags.STEER_RATE_LIMITED,
  )
  SUBARU_FORESTER_HYBRID = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Forester Hybrid 2020")],
    SUBARU_FORESTER.specs,
    flags=SubaruFlags.HYBRID,
  )
  # Pre-global
  SUBARU_FORESTER_PREGLOBAL = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Forester 2017-18")],
    CarSpecs(mass=1568, wheelbase=2.67, steerRatio=20),
    {Bus.pt: 'subaru_forester_2017_generated'},
    flags=SubaruFlags.PREGLOBAL,
  )
  SUBARU_LEGACY_PREGLOBAL = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Legacy 2015-18")],
    CarSpecs(mass=1568, wheelbase=2.67, steerRatio=12.5),
    {Bus.pt: 'subaru_outback_2015_generated'},
    flags=SubaruFlags.PREGLOBAL,
  )
  SUBARU_OUTBACK_PREGLOBAL = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Outback 2015-17")],
    SUBARU_FORESTER_PREGLOBAL.specs,
    {Bus.pt: 'subaru_outback_2015_generated'},
    flags=SubaruFlags.PREGLOBAL,
  )
  SUBARU_OUTBACK_PREGLOBAL_2018 = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Outback 2018-19")],
    SUBARU_FORESTER_PREGLOBAL.specs,
    {Bus.pt: 'subaru_outback_2019_generated'},
    flags=SubaruFlags.PREGLOBAL,
  )
  # Angle LKAS
  SUBARU_FORESTER_2022 = SubaruPlatformConfig(
    [SubaruCarDocs("Subaru Forester 2022-24", "All", car_parts=CarParts.common([CarHarness.subaru_c]))],
    SUBARU_FORESTER.specs,
    flags=SubaruFlags.LKAS_ANGLE,
  )
  SUBARU_OUTBACK_2023 = SubaruGen2PlatformConfig(
    [SubaruCarDocs("Subaru Outback 2023", "All", car_parts=CarParts.common([CarHarness.subaru_d]))],
    SUBARU_OUTBACK.specs,
    flags=SubaruFlags.LKAS_ANGLE,
  )
  SUBARU_ASCENT_2023 = SubaruGen2PlatformConfig(
    [SubaruCarDocs("Subaru Ascent 2023", "All", car_parts=CarParts.common([CarHarness.subaru_d]))],
    SUBARU_ASCENT.specs,
    flags=SubaruFlags.LKAS_ANGLE,
  )


SUBARU_VERSION_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(uds.DATA_IDENTIFIER_TYPE.APPLICATION_DATA_IDENTIFICATION)
SUBARU_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + \
  p16(uds.DATA_IDENTIFIER_TYPE.APPLICATION_DATA_IDENTIFICATION)

# The EyeSight ECU takes 10s to respond to SUBARU_VERSION_REQUEST properly,
# log this alternate manufacturer-specific query
SUBARU_ALT_VERSION_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(0xf100)
SUBARU_ALT_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + \
  p16(0xf100)

FW_QUERY_CONFIG = FwQueryConfig(
  requests=[
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, SUBARU_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, SUBARU_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.abs, Ecu.eps, Ecu.fwdCamera, Ecu.engine, Ecu.transmission],
      logging=True,
    ),
    # Non-OBD requests
    # Some Eyesight modules fail on TESTER_PRESENT_REQUEST
    # TODO: check if this resolves the fingerprinting issue for the 2023 Ascent and other new Subaru cars
    Request(
      [SUBARU_VERSION_REQUEST],
      [SUBARU_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.fwdCamera],
      bus=0,
    ),
    Request(
      [SUBARU_ALT_VERSION_REQUEST],
      [SUBARU_ALT_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.fwdCamera],
      bus=0,
      logging=True,
    ),
    Request(
      [StdQueries.DEFAULT_DIAGNOSTIC_REQUEST, StdQueries.TESTER_PRESENT_REQUEST, SUBARU_VERSION_REQUEST],
      [StdQueries.DEFAULT_DIAGNOSTIC_RESPONSE, StdQueries.TESTER_PRESENT_RESPONSE, SUBARU_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.fwdCamera],
      bus=0,
      logging=True,
    ),
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, SUBARU_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, SUBARU_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.abs, Ecu.eps, Ecu.fwdCamera, Ecu.engine, Ecu.transmission],
      bus=0,
    ),
    # GEN2 powertrain bus query
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, SUBARU_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, SUBARU_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.abs, Ecu.eps, Ecu.fwdCamera, Ecu.engine, Ecu.transmission],
      bus=1,
      obd_multiplexing=False,
    ),
  ],
  # We don't get the EPS from non-OBD queries on GEN2 cars. Note that we still attempt to match when it exists
  non_essential_ecus={
    Ecu.eps: list(CAR.with_flags(SubaruFlags.GLOBAL_GEN2)),
  }
)

DBC = CAR.create_dbc_map()
