#pragma once

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/subaru_common.h"

// Preglobal platform
// 0x161 is ES_CruiseThrottle
// 0x164 is ES_LKAS

#define MSG_SUBARU_PG_CruiseControl         0x144U
#define MSG_SUBARU_PG_Throttle              0x140U
#define MSG_SUBARU_PG_Wheel_Speeds          0xD4U
#define MSG_SUBARU_PG_Brake_Pedal           0xD1U
#define MSG_SUBARU_PG_Brake_Type            0xD3U
#define MSG_SUBARU_PG_ES_Brake              0x160U
#define MSG_SUBARU_PG_ES_Status             0x162U
#define MSG_SUBARU_PG_ES_DashStatus         0x163U
#define MSG_SUBARU_PG_ES_LKAS               0x164U
#define MSG_SUBARU_PG_ES_Distance           0x161U
#define MSG_SUBARU_PG_ES_STATIC_1           0x325U
#define MSG_SUBARU_PG_ES_22A                0x22AU
#define MSG_SUBARU_PG_ES_UDS_Request        0x787U
#define MSG_SUBARU_PG_Steering_Torque       0x371U

#define SUBARU_PG_MAIN_BUS 0U
#define SUBARU_PG_CAM_BUS  2U

// ES_DashStatus is TX'd so Forester LKAS_Button (bit 38) can be cleared on the car bus
// while still reading the real button from the camera bus for MADS.
#define SUBARU_PG_COMMON_TX_MSGS \
  {MSG_SUBARU_PG_ES_Distance,   SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \
  {MSG_SUBARU_PG_ES_LKAS,       SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \
  {MSG_SUBARU_PG_ES_DashStatus, SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \
  {MSG_SUBARU_PG_ES_UDS_Request, SUBARU_PG_CAM_BUS, 8, .check_relay = false}, \

#define SUBARU_PG_STOP_AND_GO_TX_MSGS \
  {MSG_SUBARU_PG_Throttle,    SUBARU_PG_CAM_BUS,  8, .check_relay = false}, \
  {MSG_SUBARU_PG_Brake_Pedal, SUBARU_PG_CAM_BUS,  4, .check_relay = false}, \

// Forester longitudinal. Stock camera copies of these are blocked while openpilot sends them.
// ES_STATIC_1 (0x325) carries EyeSight's fault layout; block and replace so the car never
// sees EyeSight declaring itself not ready while we are spoofing long. 0x22a is blocked for
// the same reason: its counter pair jumps when EyeSight faults.
#define SUBARU_PG_LONG_TX_MSGS \
  {MSG_SUBARU_PG_ES_Brake,    SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \
  {MSG_SUBARU_PG_ES_Status,   SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \
  {MSG_SUBARU_PG_ES_STATIC_1, SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \
  {MSG_SUBARU_PG_ES_22A,      SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \

// EyeSight faults ~0.5 s after the car's Brake_Type stops matching its own ES_Brake. With
// openpilot long the car's Brake_Type and Throttle are kept from the camera, and openpilot
// relays each frame carrying the camera's own cruise brake bit (and a standstill gas tap).
#define SUBARU_PG_LONG_RELAY_TX_MSGS \
  {MSG_SUBARU_PG_Brake_Type,  SUBARU_PG_CAM_BUS,  7, .check_relay = true}, \
  {MSG_SUBARU_PG_Throttle,    SUBARU_PG_CAM_BUS,  8, .check_relay = true}, \

// 10 frames: 200 ms of Brake_Type, 100 ms of Throttle
#define SUBARU_PG_PEDAL_HISTORY_LEN 10U
#define SUBARU_PG_GAS_TAP_PEDAL 5U

static bool subaru_pg_reversed_driver_torque = false;
static bool subaru_pg_brake_pedal_history[SUBARU_PG_PEDAL_HISTORY_LEN];
static uint8_t subaru_pg_brake_pedal_idx = 0U;
static uint8_t subaru_pg_throttle_pedal_history[SUBARU_PG_PEDAL_HISTORY_LEN];
static uint8_t subaru_pg_throttle_pedal_idx = 0U;

static bool subaru_pg_seen_brake_pedal(bool pressed) {
  bool seen = false;
  for (uint8_t i = 0U; i < SUBARU_PG_PEDAL_HISTORY_LEN; i++) {
    if (subaru_pg_brake_pedal_history[i] == pressed) {
      seen = true;
    }
  }
  return seen;
}

static bool subaru_pg_seen_throttle_pedal(uint8_t pedal) {
  bool seen = false;
  for (uint8_t i = 0U; i < SUBARU_PG_PEDAL_HISTORY_LEN; i++) {
    if (subaru_pg_throttle_pedal_history[i] == pedal) {
      seen = true;
    }
  }
  return seen;
}

// Forester LKAS_Button is a latch (each click toggles bit 38 and it stays). Panda MADS
// engages on a rising edge of mads_button_press, so pulse PRESSED for one frame on
// either edge. Level-tracking only engaged on 0→1, which is the second click.
static bool subaru_pg_lkas_button_valid = false;
static bool subaru_pg_lkas_button_last = false;
static bool subaru_pg_longitudinal = false;
// The Brake_Pedal byte in 0xD1 blips to 1 for a single frame at brake apply/release
// transitions under cruise braking. Brake_Type's Brake_Pedal_On (bit 46) is the brake
// module's clean switch report, so once Brake_Type frames are seen (long mode) the
// pressed state follows bit 46 instead of the 0xD1 byte.
static bool subaru_pg_brake_type_seen = false;
static bool subaru_pg_brake_pedal_on = false;

static void subaru_preglobal_rx_hook(const CANPacket_t *msg) {
  if (msg->bus == SUBARU_PG_MAIN_BUS) {
    if (msg->addr == MSG_SUBARU_PG_Steering_Torque) {
      // Steer_Torque_Sensor: bits 29-39 (11-bit signed). GET_BYTES is little-endian.
      int torque_driver_new = to_signed(GET_BYTES(msg, 3, 2) >> 5, 11);
      torque_driver_new = subaru_pg_reversed_driver_torque ? -torque_driver_new : torque_driver_new;
      update_sample(&torque_driver, torque_driver_new);
    }

    // enter controls on rising edge of ACC, exit controls on ACC off
    if (msg->addr == MSG_SUBARU_PG_CruiseControl) {
      bool cruise_engaged = (msg->data[6] >> 1) & 1U;
      pcm_cruise_check(cruise_engaged);
      acc_main_on = GET_BIT(msg, 48U);
    }

    // update vehicle moving with any non-zero wheel speed
    if (msg->addr == MSG_SUBARU_PG_Wheel_Speeds) {
      vehicle_moving = (GET_BYTES(msg, 0, 4) | GET_BYTES(msg, 4, 4)) != 0U;

      uint32_t fl = GET_BYTES(msg, 0, 2);
      uint32_t fr = GET_BYTES(msg, 2, 2);
      uint32_t rl = GET_BYTES(msg, 4, 2);
      uint32_t rr = GET_BYTES(msg, 6, 2);
      UPDATE_VEHICLE_SPEED((fl + fr + rl + rr) / 4.0 * 0.0592 * KPH_TO_MS);
    }

    if (msg->addr == MSG_SUBARU_PG_Brake_Pedal) {
      if (subaru_pg_brake_type_seen) {
        brake_pressed = subaru_pg_brake_pedal_on;
      } else {
        brake_pressed = ((GET_BYTES(msg, 0, 4) >> 16) & 0xFFU) > 0U;
      }
    }

    if (msg->addr == MSG_SUBARU_PG_Brake_Type) {
      subaru_pg_brake_type_seen = true;
      subaru_pg_brake_pedal_on = GET_BIT(msg, 46U);
      brake_pressed = subaru_pg_brake_pedal_on;
      subaru_pg_brake_pedal_history[subaru_pg_brake_pedal_idx] = GET_BIT(msg, 46U);
      subaru_pg_brake_pedal_idx = (subaru_pg_brake_pedal_idx + 1U) % SUBARU_PG_PEDAL_HISTORY_LEN;
    }

    if (msg->addr == MSG_SUBARU_PG_Throttle) {
      gas_pressed = msg->data[0] != 0U;
      subaru_pg_throttle_pedal_history[subaru_pg_throttle_pedal_idx] = msg->data[0];
      subaru_pg_throttle_pedal_idx = (subaru_pg_throttle_pedal_idx + 1U) % SUBARU_PG_PEDAL_HISTORY_LEN;
    }
  }

  // Forester pre-global LKAS button: ES_DashStatus (0x163) bit 38 on camera bus.
  // Only reached when the message is rx-whitelisted (PREGLOBAL_LKAS_BUTTON).
  if ((msg->bus == SUBARU_PG_CAM_BUS) && (msg->addr == MSG_SUBARU_PG_ES_DashStatus)) {
    const bool cur = GET_BIT(msg, 38U);
    if (subaru_pg_lkas_button_valid && (cur != subaru_pg_lkas_button_last)) {
      mads_button_press = MADS_BUTTON_PRESSED;
    } else {
      mads_button_press = MADS_BUTTON_NOT_PRESSED;
    }
    subaru_pg_lkas_button_last = cur;
    subaru_pg_lkas_button_valid = true;
  }
}

static bool subaru_preglobal_tx_hook(const CANPacket_t *msg) {
  // Pre-global driver torque limits, as upstream and every fork use. These must be at
  // least as loose as CarControllerParams (Forester uses the same 75 / 10), or panda
  // rejects torque that carcontroller already clipped.
  const TorqueSteeringLimits SUBARU_PG_STEERING_LIMITS = {
    .max_torque = 2047,
    .max_rt_delta = 940,
    .max_rate_up = 50,
    .max_rate_down = 70,
    .driver_torque_multiplier = 10,
    .driver_torque_allowance = 75,
    .type = TorqueDriverLimited,
  };

  bool tx = true;

  // steer cmd checks
  if (msg->addr == MSG_SUBARU_PG_ES_LKAS) {
    int desired_torque = ((GET_BYTES(msg, 0, 4) >> 8) & 0x1FFFU);
    desired_torque = -1 * to_signed(desired_torque, 13);

    bool steer_req = GET_BIT(msg, 24U);  // LKAS_Active

    if (steer_torque_cmd_checks(desired_torque, steer_req, SUBARU_PG_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // Forester long. 808 is no power. Brake pressure is bits 0-15 of ES_Brake.
  // Cruise_RPM is echoed from EyeSight and is not forced to a single inactive value.
  if (subaru_pg_longitudinal) {
    const LongitudinalLimits SUBARU_PG_LONG_LIMITS = {
      .min_gas = 808,
      .max_gas = 4000,
      .inactive_gas = 808,
      .max_brake = 500,
    };

    if (msg->addr == MSG_SUBARU_PG_ES_Distance) {
      int cruise_throttle = GET_BYTES(msg, 0, 2) & 0xFFFU;
      if (longitudinal_gas_checks(cruise_throttle, SUBARU_PG_LONG_LIMITS)) {
        tx = false;
      }
    }

    if (msg->addr == MSG_SUBARU_PG_ES_Brake) {
      int brake_pressure = GET_BYTES(msg, 0, 2);
      if (longitudinal_brake_checks(brake_pressure, SUBARU_PG_LONG_LIMITS)) {
        tx = false;
      }
    }

    if (msg->addr == MSG_SUBARU_PG_ES_Status) {
      int cruise_rpm = GET_BYTES(msg, 2, 2);
      if (cruise_rpm > 4000) {
        tx = false;
      }
    }

    // the copy's driver brake pedal must be one the car reported
    if ((msg->addr == MSG_SUBARU_PG_Brake_Type) && !subaru_pg_seen_brake_pedal(GET_BIT(msg, 46U))) {
      tx = false;
    }

    // the copy's pedal must be the car's, except the gas tap that releases the camera's
    // standstill hold, allowed only while engaged below walking pace
    if (msg->addr == MSG_SUBARU_PG_Throttle) {
      bool hold_release_tap = (msg->data[0] == SUBARU_PG_GAS_TAP_PEDAL) && controls_allowed &&
                              ((vehicle_speed.max / VEHICLE_SPEED_FACTOR) < 2.0);
      if (!(subaru_pg_seen_throttle_pedal(msg->data[0]) || hold_release_tap)) {
        tx = false;
      }
    }
  }
  return tx;
}

static safety_config subaru_preglobal_init(uint16_t param) {
  static const CanMsg SUBARU_PG_TX_MSGS[] = {
    SUBARU_PG_COMMON_TX_MSGS
  };

  // stop-and-go's pedal spoofs are replaced by the relay under long
  static const CanMsg SUBARU_PG_LONG_ONLY_TX_MSGS[] = {
    SUBARU_PG_COMMON_TX_MSGS
    SUBARU_PG_LONG_TX_MSGS
    SUBARU_PG_LONG_RELAY_TX_MSGS
  };

  static const CanMsg subaru_pg_stop_and_go_tx_msgs[] = {
    SUBARU_PG_COMMON_TX_MSGS
    SUBARU_PG_STOP_AND_GO_TX_MSGS
  };

  subaru_common_init();
  subaru_pg_lkas_button_valid = false;
  subaru_pg_lkas_button_last = false;
  subaru_pg_brake_type_seen = false;
  subaru_pg_brake_pedal_on = false;
  for (uint8_t i = 0U; i < SUBARU_PG_PEDAL_HISTORY_LEN; i++) {
    subaru_pg_brake_pedal_history[i] = false;
    subaru_pg_throttle_pedal_history[i] = 0U;
  }
  subaru_pg_brake_pedal_idx = 0U;
  subaru_pg_throttle_pedal_idx = 0U;

  const uint16_t SUBARU_PG_PARAM_LONGITUDINAL = 2;
  const uint16_t SUBARU_PG_PARAM_REVERSED_DRIVER_TORQUE = 4;
  const uint16_t SUBARU_PG_PARAM_LKAS_BUTTON = 8;

  subaru_pg_reversed_driver_torque = GET_FLAG(param, SUBARU_PG_PARAM_REVERSED_DRIVER_TORQUE);
  subaru_pg_longitudinal = GET_FLAG(param, SUBARU_PG_PARAM_LONGITUDINAL);
  const bool lkas_button = GET_FLAG(param, SUBARU_PG_PARAM_LKAS_BUTTON);

  safety_config ret;
  if (lkas_button) {
    if (subaru_pg_longitudinal) {
      // Brake_Type must be rx-whitelisted so the rx hook records the pedal the relay is checked against
      static RxCheck subaru_preglobal_forester_long_rx_checks[] = {
        {.msg = {{MSG_SUBARU_PG_Throttle,        SUBARU_PG_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_PG_Steering_Torque, SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_PG_CruiseControl,   SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_PG_Wheel_Speeds,    SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_PG_Brake_Pedal,     SUBARU_PG_MAIN_BUS, 4, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_PG_Brake_Type,      SUBARU_PG_MAIN_BUS, 7, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_PG_ES_DashStatus,   SUBARU_PG_CAM_BUS,  8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      };

      ret = BUILD_SAFETY_CFG(subaru_preglobal_forester_long_rx_checks, SUBARU_PG_LONG_ONLY_TX_MSGS);
    } else {
      // Forester-only: cam ES_DashStatus must be rx-whitelisted or panda never runs rx_hook for LKAS_Button.
      static RxCheck subaru_preglobal_forester_rx_checks[] = {
        {.msg = {{MSG_SUBARU_PG_Throttle,        SUBARU_PG_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_PG_Steering_Torque, SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_PG_CruiseControl,   SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_PG_Wheel_Speeds,    SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_PG_Brake_Pedal,     SUBARU_PG_MAIN_BUS, 4, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
        {.msg = {{MSG_SUBARU_PG_ES_DashStatus,   SUBARU_PG_CAM_BUS,  8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      };

      ret = subaru_stop_and_go ? BUILD_SAFETY_CFG(subaru_preglobal_forester_rx_checks, subaru_pg_stop_and_go_tx_msgs) : \
                                 BUILD_SAFETY_CFG(subaru_preglobal_forester_rx_checks, SUBARU_PG_TX_MSGS);
    }
  } else {
    // TODO: do checksum and counter checks after adding the signals to the outback dbc file
    static RxCheck subaru_preglobal_rx_checks[] = {
      {.msg = {{MSG_SUBARU_PG_Throttle,        SUBARU_PG_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{MSG_SUBARU_PG_Steering_Torque, SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{MSG_SUBARU_PG_CruiseControl,   SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{MSG_SUBARU_PG_Wheel_Speeds,    SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{MSG_SUBARU_PG_Brake_Pedal,     SUBARU_PG_MAIN_BUS, 4, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };

    // Long is Forester only (always with LKAS_BUTTON). Long without it gets no long TX msgs.
    ret = subaru_stop_and_go ? BUILD_SAFETY_CFG(subaru_preglobal_rx_checks, subaru_pg_stop_and_go_tx_msgs) : \
                               BUILD_SAFETY_CFG(subaru_preglobal_rx_checks, SUBARU_PG_TX_MSGS);
  }
  return ret;
}

const safety_hooks subaru_preglobal_hooks = {
  .init = subaru_preglobal_init,
  .rx = subaru_preglobal_rx_hook,
  .tx = subaru_preglobal_tx_hook,
};
