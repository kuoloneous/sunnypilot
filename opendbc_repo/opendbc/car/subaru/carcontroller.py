import math
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, make_tester_present_msg, rate_limit
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import apply_driver_steer_torque_limits, common_fault_avoidance
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.values import CAR, DBC, GLOBAL_ES_ADDR, CanBus, CarControllerParams, SubaruFlags

from opendbc.sunnypilot.car.subaru.stop_and_go import SnGCarController

# FIXME: These limits aren't exact. The real limit is more than likely over a larger time period and
# involves the total steering angle change rather than rate, but these limits work well for now
MAX_STEER_RATE = 25  # deg/s
MAX_STEER_RATE_FRAMES = 7  # tx control frames needed before torque can be cut
CANCEL_HOLDOFF_FRAMES = 15  # 150 ms. Don't cancel cruise right after the driver engages it
PG_GAS_TAP_PEDAL = 5  # raw Throttle_Pedal; the camera starts releasing its standstill hold at 2
PG_GAS_TAP_MAX_FRAMES = 200  # 2 s
PG_GRADE_FF_MAX = 1.5  # m/s^2
PG_ACCEL_RATE_LIMIT = 4.0  # m/s^2/s, backstop for the engage edge
# TEST CONSTANT. Below ~15 m/s the FA20DIT wastegate integrator winds on a jump this
# large and boost arrives late. Tighten only under that speed; highway planning stays
# on the 4.0 backstop. Revisit after a drive.
PG_ACCEL_RATE_LIMIT_LOW = 1.75  # m/s^2/s
PG_ACCEL_RATE_LOW_SPEED = 15.0  # m/s


class CarController(CarControllerBase, SnGCarController):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    SnGCarController.__init__(self, CP, CP_SP)
    self.apply_torque_last = 0

    self.cruise_button_prev = 0
    self.cruise_enabled_prev = False
    self.cruise_enabled_frame = -CANCEL_HOLDOFF_FRAMES
    self.es_22a_counter = None
    self.pg_brake_last = 0
    self.pg_throttle_last = CarControllerParams.PG_THROTTLE_INACTIVE
    self.pg_leaving_hold = False
    self.pg_gas_tap_frames = 0
    self.pg_low_speed_mode = False
    self.pg_decel_req = False
    self.pg_crawl_floor = 0.0
    self.pg_rpm_last = None
    self.pg_accel_last = 0.0
    self.pg_braking = False
    # Raw pitch is noisy enough to chatter the throttle; grade changes slowly.
    self.pg_pitch = FirstOrderFilter(0.0, 0.5, DT_CTRL)
    self.steer_rate_counter = 0

    self.p = CarControllerParams(CP)
    self.packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    hud_control = CC.hudControl
    pcm_cancel_cmd = CC.cruiseControl.cancel

    if CS.out.cruiseState.enabled and not self.cruise_enabled_prev:
      self.cruise_enabled_frame = self.frame
    self.cruise_enabled_prev = CS.out.cruiseState.enabled

    # Every cycle, so the filter has converged by the time long engages.
    if len(CC.orientationNED) == 3:
      self.pg_pitch.update(CC.orientationNED[1])

    can_sends = []

    # *** steering ***
    if (self.frame % self.p.STEER_STEP) == 0:
      apply_torque = int(round(actuators.torque * self.p.STEER_MAX))

      # limits due to driver torque

      new_torque = int(round(apply_torque))
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.p)

      if not CC.latActive:
        apply_torque = 0

      if self.CP.flags & SubaruFlags.PREGLOBAL:
        can_sends.append(subarucan.create_preglobal_steering_control(self.packer, self.frame // self.p.STEER_STEP, apply_torque, CC.latActive))
      else:
        apply_steer_req = CC.latActive

        if self.CP.flags & SubaruFlags.STEER_RATE_LIMITED:
          # Steering rate fault prevention
          self.steer_rate_counter, apply_steer_req = \
            common_fault_avoidance(abs(CS.out.steeringRateDeg) > MAX_STEER_RATE, apply_steer_req,
                                   self.steer_rate_counter, MAX_STEER_RATE_FRAMES)

        can_sends.append(subarucan.create_steering_control(self.packer, apply_torque, apply_steer_req))

      self.apply_torque_last = apply_torque

    # *** longitudinal ***

    if CC.longActive:
      apply_throttle = int(round(np.interp(actuators.accel, CarControllerParams.THROTTLE_LOOKUP_BP, CarControllerParams.THROTTLE_LOOKUP_V)))
      apply_rpm = int(round(np.interp(actuators.accel, CarControllerParams.RPM_LOOKUP_BP, CarControllerParams.RPM_LOOKUP_V)))
      apply_brake = int(round(np.interp(actuators.accel, CarControllerParams.BRAKE_LOOKUP_BP, CarControllerParams.BRAKE_LOOKUP_V)))

      # limit min and max values
      cruise_throttle = np.clip(apply_throttle, CarControllerParams.THROTTLE_MIN, CarControllerParams.THROTTLE_MAX)
      cruise_rpm = np.clip(apply_rpm, CarControllerParams.RPM_MIN, CarControllerParams.RPM_MAX)
      cruise_brake = np.clip(apply_brake, CarControllerParams.BRAKE_MIN, CarControllerParams.BRAKE_MAX)
    else:
      cruise_throttle = CarControllerParams.THROTTLE_INACTIVE
      cruise_rpm = CarControllerParams.RPM_MIN
      cruise_brake = CarControllerParams.BRAKE_MIN

    # *** alerts and pcm cancel ***
    if self.CP.flags & SubaruFlags.PREGLOBAL:
      if self.frame % 5 == 0:
        forester = self.CP.carFingerprint == CAR.SUBARU_FORESTER_PREGLOBAL

        # Forester: after SET/RES engages cruise, openpilot takes a few cycles to enable.
        # Cancelling in that gap would undo the driver's engage, so give it time.
        if forester and (self.frame - self.cruise_enabled_frame) < CANCEL_HOLDOFF_FRAMES:
          pcm_cancel_cmd = False

        # 1 = main, 2 = set shallow, 3 = set deep, 4 = resume shallow, 5 = resume deep
        mocked = True
        # disengage ACC when OP is disengaged
        if pcm_cancel_cmd:
          cruise_button = 1
        # turn main on if off and past start-up state
        elif not CS.out.cruiseState.available and CS.ready:
          cruise_button = 1
        else:
          cruise_button = CS.cruise_button
          mocked = False

        # unstick previous mocked button press. A repeated main press would read as a hold and
        # clear the set speed. Forester passes the driver's own presses through unchanged, so
        # holding main still works like stock.
        unstick = mocked or not forester
        if unstick and cruise_button == 1 and self.cruise_button_prev == 1:
          cruise_button = 0
        self.cruise_button_prev = cruise_button if unstick else 0

        # EyeSight ends its own standstill hold by synthesising a Main press
        # (Cruise_Button=1 with Signal2=3) ~26 s after stopping (route
        # 00000049, hands off). Forwarded, that cancels cruise, so while
        # openpilot is holding at a standstill drop the synthetic press and
        # keep holding. A real Main press while moving never carries
        # Signal2=3, our own mocked cancels are untouched, and the brake
        # pedal still cancels cruise via Brake_Type.Brake_Pedal_On.
        if (forester and not mocked and cruise_button == 1 and CC.longActive and CS.out.standstill
            and int(CS.es_distance_msg.get("Signal2", 0)) == 3):
          cruise_button = 0

        if self.CP.openpilotLongitudinalControl:
          if CC.longActive and not CS.out.gasPressed:
            dt = DT_CTRL * 5  # this block runs at 20 Hz
            # 4 m/s^2/s is only the engage-edge backstop. Under ~15 m/s the turbo will
            # not track a jump that large. TEST CONSTANT: see PG_ACCEL_RATE_LIMIT_LOW.
            rate = PG_ACCEL_RATE_LIMIT_LOW if CS.out.vEgo < PG_ACCEL_RATE_LOW_SPEED else PG_ACCEL_RATE_LIMIT
            # Leaving a standstill, don't drag pg_accel_last up from -2.0 stopAccel at 1.75/s.
            if CS.out.standstill and actuators.accel > CarControllerParams.PG_STANDSTILL_RELEASE_ACCEL and self.pg_accel_last < 0.0:
              self.pg_accel_last = 0.0
            accel = rate_limit(actuators.accel, self.pg_accel_last, -rate * dt, rate * dt)
            self.pg_accel_last = accel

            # Latched on the planner request, not accel_ff: uphill grade is positive and
            # would clear the latch exactly where the throttle cut and crawl floor are needed.
            # At standstill, release immediately once the planner asks to go.
            if CS.out.standstill and actuators.accel > CarControllerParams.PG_STANDSTILL_RELEASE_ACCEL:
              self.pg_decel_req = False
            elif self.pg_decel_req:
              self.pg_decel_req = accel < CarControllerParams.PG_DECEL_REQ_OFF
            else:
              self.pg_decel_req = accel < CarControllerParams.PG_DECEL_REQ_ON

            # The lookups are for flat ground. Route 0000004a: on a ~4 deg climb a -0.45
            # request was sent as a light brake and gravity made it -1.2 to -1.8, down to
            # a stop. Pitch is positive uphill, where the car needs more drive.
            accel_grade = float(np.clip(math.sin(self.pg_pitch.x) * ACCELERATION_DUE_TO_GRAVITY,
                                        -PG_GRADE_FF_MAX, PG_GRADE_FF_MAX))
            # Holding at a stop, grade may only add brake: easing the hold uphill risks a rollback.
            # Once leaving standstill (pg_decel_req cleared), allow uphill grade FF so launch has power.
            if CS.out.standstill and self.pg_decel_req:
              accel_grade = min(accel_grade, 0.0)
            accel_ff = accel + accel_grade

            # RPM is the spool actuator: raise Cruise_RPM with transient planner accel.
            # Below highway speed, grade stays off RPM so a steady climb does not spin the CVT.
            # From 75 mph up, route 64 sagged until RPM rose with the climb, so add a faded
            # uphill grade term and keep the same boost cap. Slew stays 2000/s up, 400/s down.
            rpm_hold = float(np.interp(CS.out.vEgo, CarControllerParams.PG_RPM_HOLD_BP, CarControllerParams.PG_RPM_HOLD_V))
            rpm_gain = float(np.interp(CS.out.vEgo, CarControllerParams.PG_RPM_GAIN_BP, CarControllerParams.PG_RPM_GAIN_V)) \
              if accel >= 0.0 else CarControllerParams.PG_RPM_GAIN_DOWN
            rpm_offset = min(accel * rpm_gain, CarControllerParams.PG_RPM_BOOST_MAX)
            if accel_grade > 0.0:
              grade_rpm_gain = float(np.interp(CS.out.vEgo, CarControllerParams.PG_RPM_GRADE_BP,
                                               CarControllerParams.PG_RPM_GRADE_V))
              rpm_offset = min(rpm_offset + accel_grade * grade_rpm_gain, CarControllerParams.PG_RPM_BOOST_MAX)
            if self.pg_rpm_last is None:
              self.pg_rpm_last = rpm_hold
            self.pg_rpm_last = rate_limit(rpm_hold + rpm_offset, self.pg_rpm_last,
                                          -CarControllerParams.PG_RPM_RATE_DOWN * dt, CarControllerParams.PG_RPM_RATE_UP * dt)
            cruise_rpm = int(np.clip(round(self.pg_rpm_last), CarControllerParams.PG_RPM_MIN, CarControllerParams.PG_RPM_MAX))

            thr_hold = float(np.interp(CS.out.vEgo, CarControllerParams.PG_THROTTLE_HOLD_BP, CarControllerParams.PG_THROTTLE_HOLD_V))
            if accel_ff >= 0.0:
              # No throttle step. On this turbo a 173-447 count step is an unreachable
              # boost target at 1200-1700 rpm.
              thr_gain = float(np.interp(CS.out.vEgo, CarControllerParams.PG_THROTTLE_GAIN_BP, CarControllerParams.PG_THROTTLE_GAIN_V))
              thr_raw = thr_hold + accel_ff * thr_gain
            else:
              floor_at = float(np.interp(CS.out.vEgo, CarControllerParams.PG_THROTTLE_DECEL_FLOOR_BP,
                                         CarControllerParams.PG_THROTTLE_DECEL_FLOOR_V))
              thr_raw = thr_hold + accel_ff * (thr_hold - CarControllerParams.PG_THROTTLE_INACTIVE) / floor_at
            if self.pg_decel_req:
              keep = float(np.interp(CS.out.vEgo, CarControllerParams.PG_THR_DECEL_CUT_BP,
                                     CarControllerParams.PG_THR_DECEL_CUT_V))
              thr_raw = CarControllerParams.PG_THROTTLE_INACTIVE + (thr_raw - CarControllerParams.PG_THROTTLE_INACTIVE) * keep
            cruise_throttle = int(round(thr_raw))

            # Brake only the remainder after crediting the decel the throttle has actually
            # closed. A throttle near hold is not slowing the car and is not credited.
            thr_span = max(thr_hold - CarControllerParams.PG_THROTTLE_INACTIVE, 1.0)
            thr_closed = float(np.clip((thr_hold - cruise_throttle) / thr_span, 0.0, 1.0))
            accel_thr_min = float(np.interp(CS.out.vEgo, CarControllerParams.PG_THR_DECEL_BP,
                                            CarControllerParams.PG_THR_DECEL_V)) * thr_closed
            brake_accel = min(0.0, accel_ff - accel_thr_min)
            cruise_brake = int(round(np.interp(brake_accel, CarControllerParams.PG_BRAKE_LOOKUP_BP,
                                               CarControllerParams.PG_BRAKE_LOOKUP_V)))
            threshold = CarControllerParams.PG_BRAKE_DEADBAND_RELEASE if self.pg_braking else CarControllerParams.PG_BRAKE_DEADBAND
            if cruise_brake < threshold:
              cruise_brake = 0
            self.pg_braking = cruise_brake > 0

            # Crawl brake floor: below walking pace, torque-converter creep overpowers the
            # mid-speed brake map. Keyed on the planner request so uphill grade doesn't disable it.
            # At standstill, drop immediately once the latch clears so resume isn't held by the 0.39 s ramp.
            crawl_target = float(np.interp(CS.out.vEgo, CarControllerParams.PG_CRAWL_BRAKE_BP,
                                           CarControllerParams.PG_CRAWL_BRAKE_V)) if self.pg_decel_req else 0.0
            if CS.out.standstill and not self.pg_decel_req:
              self.pg_crawl_floor = 0.0
            else:
              crawl_step = CarControllerParams.PG_CRAWL_BRAKE_RATE * dt
              self.pg_crawl_floor = rate_limit(crawl_target, self.pg_crawl_floor, -crawl_step, crawl_step)
            cruise_brake = max(cruise_brake, int(round(self.pg_crawl_floor)))

            cruise_throttle = int(np.clip(cruise_throttle, CarControllerParams.PG_THROTTLE_INACTIVE, CarControllerParams.PG_THROTTLE_MAX))
            cruise_brake = int(np.clip(cruise_brake, 0, CarControllerParams.PG_BRAKE_MAX))
            # Stock never steps pressure: every brake onset starts at 5-8 and rises at most
            # ~550/s. Match that so the first frame is never a 0 -> 25+ jump. After the deadband.
            brake_limit = 8 if self.pg_brake_last == 0 else self.pg_brake_last + 25
            cruise_brake = min(cruise_brake, brake_limit)

            # EyeSight's own cruise keeps running and faults once the car moves on from a brake it
            # asked for and did not get, so it is never given less than it asks. Its standstill hold
            # is the exception: it lets go only for the gas tap, which waits for our brake to be off.
            cam_brake = int(CS.es_brake_msg.get("Brake_Pressure", 0))
            cam_acc_braking = bool(CS.es_brake_msg.get("Cruise_Brake_Active", 0)) and CS.out.cruiseState.enabled
            if CS.out.standstill and cruise_brake == 0 and cruise_throttle > CarControllerParams.PG_THROTTLE_INACTIVE:
              self.pg_leaving_hold = True
            elif not cam_acc_braking or cruise_brake > 0:
              self.pg_leaving_hold = False
            if cam_acc_braking and cam_brake > cruise_brake and not self.pg_leaving_hold:
              cruise_brake = min(cam_brake, CarControllerParams.PG_BRAKE_MAX)
              # Do not drive against the camera's brake.
              cruise_throttle = CarControllerParams.PG_THROTTLE_INACTIVE
          else:
            # 808 is what EyeSight holds with cruise off. Gas override keeps the driver's pedal.
            cruise_throttle = CarControllerParams.PG_THROTTLE_INACTIVE
            cruise_brake = 0
            self.pg_leaving_hold = False
            self.pg_decel_req = False
            self.pg_crawl_floor = 0.0
            self.pg_rpm_last = None
            self.pg_accel_last = 0.0
            self.pg_braking = False
            cruise_rpm = int(np.interp(CS.out.vEgo, CarControllerParams.PG_RPM_HOLD_BP, CarControllerParams.PG_RPM_HOLD_V))
          self.pg_brake_last = cruise_brake
          self.pg_throttle_last = cruise_throttle

          # Stock Signal2 switches between 11.3 and 11.6 m/s
          if CS.out.vEgo < 11.4:
            self.pg_low_speed_mode = True
          elif CS.out.vEgo > 11.55:
            self.pg_low_speed_mode = False

          can_sends.append(subarucan.create_preglobal_es_distance(self.packer, cruise_button, CS.es_distance_msg,
                                                                  cruise_throttle, cruise_brake > 0,
                                                                  low_speed_mode=self.pg_low_speed_mode,
                                                                  lead_visible=hud_control.leadVisible))
          # Only force Cruise_Activated while the car itself still has cruise on and the brake is
          # not pressed. Once either ends, mirror EyeSight so we never claim an ended cruise state.
          force_active = bool(CC.longActive and CS.out.cruiseState.enabled and not CS.out.brakePressed)
          can_sends.append(subarucan.create_preglobal_es_brake(self.packer, CS.es_brake_msg, force_active, cruise_brake))
          can_sends.append(subarucan.create_preglobal_es_status(self.packer, CS.es_status_msg, force_active, cruise_rpm,
                                                               brake_active=cruise_brake > 0))
        else:
          can_sends.append(subarucan.create_preglobal_es_distance(self.packer, cruise_button, CS.es_distance_msg))

        # Forester only: replace cam ES_DashStatus (0x163) with LKAS_Button and
        # Keep_Hands_On_Wheel cleared. Other pre-global platforms are unchanged.
        # With openpilot long, also mask EyeSight's Not_Ready/Cruise_On fault bits.
        if self.CP.carFingerprint == CAR.SUBARU_FORESTER_PREGLOBAL and len(CS.es_dashstatus_raw) == 8:
          can_sends.append(subarucan.create_preglobal_es_dashstatus(
            CS.es_dashstatus_raw, mask_eyesight_fault=self.CP.openpilotLongitudinalControl))

        # Forester long: replace EyeSight's 0x325 so a fault layout never reaches the car.
        # Stock rate is 10 Hz; panda blocks the camera copy while long is enabled.
        if (self.CP.openpilotLongitudinalControl and
            self.CP.carFingerprint == CAR.SUBARU_FORESTER_PREGLOBAL and
            self.frame % 10 == 0):
          can_sends.append(subarucan.create_preglobal_es_static_1(self.frame // 10))

          # Same for 0x22a: panda blocks the relay, we re-TX with continuing counters.
          if self.es_22a_counter is None:
            self.es_22a_counter = CS.es_22a_raw[0] if len(CS.es_22a_raw) == 8 else 0
          can_sends.append(subarucan.create_preglobal_es_22a(CS.es_22a_raw, self.es_22a_counter))
          self.es_22a_counter = (self.es_22a_counter + 1) & 0xFF

    else:
      if self.frame % 10 == 0:
        can_sends.append(subarucan.create_es_dashstatus(self.packer, self.frame // 10, CS.es_dashstatus_msg, CC.enabled,
                                                        self.CP.openpilotLongitudinalControl, CC.longActive, hud_control.leadVisible))

        can_sends.append(subarucan.create_es_lkas_state(self.packer, self.frame // 10, CS.es_lkas_state_msg, CC.enabled, hud_control.visualAlert,
                                                        hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                                        hud_control.leftLaneDepart, hud_control.rightLaneDepart))

        if self.CP.flags & SubaruFlags.SEND_INFOTAINMENT:
          can_sends.append(subarucan.create_es_infotainment(self.packer, self.frame // 10, CS.es_infotainment_msg, hud_control.visualAlert))

      if self.CP.openpilotLongitudinalControl:
        if self.frame % 5 == 0:
          can_sends.append(subarucan.create_es_status(self.packer, self.frame // 5, CS.es_status_msg,
                                                      self.CP.openpilotLongitudinalControl, CC.longActive, cruise_rpm))

          can_sends.append(subarucan.create_es_brake(self.packer, self.frame // 5, CS.es_brake_msg,
                                                     self.CP.openpilotLongitudinalControl, CC.longActive, cruise_brake))

          can_sends.append(subarucan.create_es_distance(self.packer, self.frame // 5, CS.es_distance_msg, 0, pcm_cancel_cmd,
                                                        self.CP.openpilotLongitudinalControl, cruise_brake > 0, cruise_throttle))
      else:
        if pcm_cancel_cmd:
          if not (self.CP.flags & SubaruFlags.HYBRID):
            bus = CanBus.alt if self.CP.flags & SubaruFlags.GLOBAL_GEN2 else CanBus.main
            can_sends.append(subarucan.create_es_distance(self.packer, CS.es_distance_msg["COUNTER"] + 1, CS.es_distance_msg, bus, pcm_cancel_cmd))

      if self.CP.flags & SubaruFlags.DISABLE_EYESIGHT:
        # Tester present (keeps eyesight disabled)
        if self.frame % 100 == 0:
          can_sends.append(make_tester_present_msg(GLOBAL_ES_ADDR, CanBus.camera, suppress_response=True))

        # Create all of the other eyesight messages to keep the rest of the car happy when eyesight is disabled
        if self.frame % 5 == 0:
          can_sends.append(subarucan.create_es_highbeamassist(self.packer))

        if self.frame % 10 == 0:
          can_sends.append(subarucan.create_es_static_1(self.packer))

        if self.frame % 2 == 0:
          can_sends.append(subarucan.create_es_static_2(self.packer))

    pg_long_relay = self.CP.openpilotLongitudinalControl and self.CP.carFingerprint == CAR.SUBARU_FORESTER_PREGLOBAL
    if pg_long_relay:
      # The panda keeps the car's Brake_Type and Throttle from the camera; each frame is relayed
      # once, in order, at the car's rate, saying what the camera itself asked for.
      cam_brake_active = bool(CS.es_brake_msg.get("Cruise_Brake_Active", 0))
      cam_brake_lights = bool(CS.es_brake_msg.get("Cruise_Brake_Lights", 0))
      leaving_the_hold = CC.longActive and CS.out.standstill and cam_brake_active and \
                         self.pg_brake_last == 0 and self.pg_throttle_last > CarControllerParams.PG_THROTTLE_INACTIVE
      self.pg_gas_tap_frames = min(self.pg_gas_tap_frames + 1, PG_GAS_TAP_MAX_FRAMES) if leaving_the_hold else 0
      gas_tap = 0 < self.pg_gas_tap_frames < PG_GAS_TAP_MAX_FRAMES
      for raw in CS.brake_type_frames:
        can_sends.append(subarucan.create_preglobal_brake_type(raw, cam_brake_active, cam_brake_lights))
      for raw in CS.throttle_frames:
        can_sends.append(subarucan.create_preglobal_throttle(raw, PG_GAS_TAP_PEDAL if gas_tap else 0))
    else:
      # under long the relay replaces stop-and-go's pedal spoofs, and the panda allows only the relay
      can_sends.extend(SnGCarController.create_stop_and_go(self, self.packer, CC, CS, self.frame))

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.p.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    self.frame += 1
    return new_actuators, can_sends
