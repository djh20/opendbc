#ifndef SAFETY_MODES_NISSAN_H
#define SAFETY_MODES_NISSAN_H

#include "opendbc/safety/declarations.h"

#define NISSAN_COMMON_RX_CHECKS                                                                                                                           \
  {.msg = {{0x185, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* STEER_TORQUE_SENSOR */  \
  {.msg = {{0x285, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x285, 1, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }}}, /* WHEEL_SPEEDS_REAR */             \
  {.msg = {{0x30f, 2, 3, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x30f, 1, 3, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }}}, /* CRUISE_STATE */                  \
  {.msg = {{0x15c, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x15c, 1, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x239, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}}}, /* GAS_PEDAL */                            \
  {.msg = {{0x454, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x454, 1, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x1cc, 0, 4, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}}}, /* DOORS_LIGHTS / BRAKE */                \

#define NISSAN_PRO_PILOT_RX_CHECKS(alt_eps_bus)                                                                                                      \
  {.msg = {{0x1B6, alt_eps_bus, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \


static const AngleSteeringLimits NISSAN_STEERING_LIMITS = {
  .max_angle = 60000,  // 600 deg, reasonable limit
  .angle_deg_to_can = 100.0f,
  .angle_rate_up_lookup = {
    {0.f, 5.f, 15.f},
    {5.f, .8f, .15f},
  },
  .angle_rate_down_lookup = {
    {0.f, 5.f, 15.f},
    {5.f, 3.5f, .4f},
  },
};

// Nissan's angle signal is inverted around 1310 degrees
static int nissan_flip_angle(uint32_t angle) {
  const float flipped = (1310.0f * NISSAN_STEERING_LIMITS.angle_deg_to_can) - (float)angle;
  return (int)flipped;
}

static void nissan_rx_hook(const CANPacket_t *msg) {
  // Altima: on camera bus, others: on pt bus
  if (msg_matches(msg, 0x185U, 0U)) {
    // Current steering angle
    // Factor is -0.01, offset is 1310. Flip to correct sign, but keep units in CAN scale
    int angle_meas_new = nissan_flip_angle(GET_BYTES_BE(msg, 2, 3) >> 6);

    // update array of samples
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  if (msg_matches(msg, 0x285U, safety_setup.nissan_alt_eps ? 1U : 0U)) {
    // Get current speed and standstill
    uint32_t right_rear = GET_BYTES_BE(msg, 0, 2);
    uint32_t left_rear = GET_BYTES_BE(msg, 2, 2);
    safety.vehicle_moving = (right_rear | left_rear) != 0U;
    uint32_t speed_sum = right_rear + left_rear;
    UPDATE_VEHICLE_SPEED((float)speed_sum / 2.0f * 0.005f * KPH_TO_MS);
  }

  // X-Trail 0x15c, Leaf 0x239
  if (msg_matches(msg, 0x15cU, safety_setup.nissan_alt_eps ? 1U : 0U) || msg_matches(msg, 0x239U, safety_setup.nissan_alt_eps ? 1U : 0U)) {
    if (msg->addr == 0x15cU) {
      safety.gas_pressed = (GET_BYTES_BE(msg, 5, 2) >> 6) > 3U;  // GAS_PEDAL
    } else {
      safety.gas_pressed = msg->data[0] > 3U;
    }
  }

  // X-trail 0x454, Leaf 0x239
  if (msg_matches(msg, 0x454U, safety_setup.nissan_alt_eps ? 1U : 0U) || msg_matches(msg, 0x239U, safety_setup.nissan_alt_eps ? 1U : 0U)) {
    if (msg->addr == 0x454U) {
      safety.brake_pressed = GET_BIT(msg, 23U);
    } else {
      safety.brake_pressed = GET_BIT(msg, 37U);
    }
  }

  // Handle cruise enabled
  if (msg_matches(msg, 0x30fU, safety_setup.nissan_alt_eps ? 1U : 2U)) {
    bool cruise_engaged = GET_BIT(msg, 3U);
    pcm_cruise_check(cruise_engaged);
  }

  if (msg_matches(msg, 0x239U, 0U)) {
    safety.acc_main_on = GET_BIT(msg, 17U);
  }

  if (msg_matches(msg, 0x1B6U, safety_setup.nissan_alt_eps ? 2U : 1U)) {
    safety.acc_main_on = GET_BIT(msg, 36U);
  }
}

// Leaf alpha longitudinal: the ADAS unit is silenced and openpilot emulates its
// propulsion/regen (0x2B0) and friction-brake (0x1C3) requests on Chassis CAN 2.
#define NISSAN_LEAF_CHASSIS_BUS 1U
#define NISSAN_LEAF_T_MIN 2100U        // most acceleration openpilot may request
#define NISSAN_LEAF_T_MAX 3415U        // stock friction-brake marker, most deceleration
#define NISSAN_LEAF_T_INACTIVE 2595U   // stock idle request
#define NISSAN_LEAF_MAX_BRAKE 659U     // 0x1C3 pressure ceiling (0.5-count units)

static bool nissan_tx_hook(const CANPacket_t *msg) {
  bool tx = true;
  bool violation = false;

  // The silenced ADAS no longer sends CRUISE_STATE, so the one openpilot emulates in its
  // place is the stock cruise state that enters and exits controls
  if (safety_setup.nissan_leaf_long && (msg->addr == 0x30fU)) {
    pcm_cruise_check(GET_BIT(msg, 3U));
  }

  // steer cmd checks
  if (msg->addr == 0x169U) {
    // Factor is -0.01, offset is 1310. Flip to correct sign, but keep units in CAN scale
    int desired_angle = nissan_flip_angle(GET_BYTES_BE(msg, 0, 3) >> 6);
    bool lka_active = GET_BIT(msg, 52U);

    if (steer_angle_cmd_checks(desired_angle, lka_active, NISSAN_STEERING_LIMITS)) {
      violation = true;
    }

    // Signal: LKAS.MAX_TORQUE
    // the EPS torque limit, at most the 1 Nm openpilot sends, which the driver can easily overpower
    const uint8_t NISSAN_MAX_LKAS_TORQUE = 100U;  // 0.01 Nm/LSB
    if (msg->data[4] > NISSAN_MAX_LKAS_TORQUE) {
      violation = true;
    }
  }

  if (safety_setup.nissan_leaf_long && (msg->bus == NISSAN_LEAF_CHASSIS_BUS)) {
    const bool long_allowed = get_longitudinal_allowed();

    // Signal: ADAS_STATUS, the ACC state the CCM needs before it will act on a request.
    // Only the state flags and the counter move in the stock frames.
    if (msg->addr == 0x28fU) {
      if ((msg->data[0] != 0U) || (msg->data[1] != 0U) ||
          ((msg->data[2] & 0xBFU) != 0x04U) || ((msg->data[3] & 0xEFU) != 0x40U) ||
          ((msg->data[4] & 0x7CU) != 0U) || (GET_BIT(msg, 39U) == 0U)) {
        violation = true;
      }
    }

    // Signal: T = PROPULSION_REQUEST.T, higher = more deceleration. The request
    // must always carry a valid inverse copy and stay inside the stock range.
    if (msg->addr == 0x2b0U) {
      uint32_t command = ((uint32_t)msg->data[2] << 4U) | (uint32_t)(msg->data[1] & 0x0FU);
      uint32_t inverse = ((uint32_t)(msg->data[1] >> 4) << 8U) | (uint32_t)msg->data[0];
      bool engaged = GET_BIT(msg, 38U);

      if ((command < NISSAN_LEAF_T_MIN) || (command > NISSAN_LEAF_T_MAX)) {
        violation = true;
      }
      if ((inverse ^ command) != 0xFFFU) {
        violation = true;
      }
      // not engaged or driver on the gas -> only the neutral request may go out
      if ((!engaged || !long_allowed) && (command != NISSAN_LEAF_T_INACTIVE)) {
        violation = true;
      }
    }

    // Signal: PROPILOT_BRAKE.BRAKE_PRESSURE, friction-brake request
    if (msg->addr == 0x1c3U) {
      uint32_t pressure = ((uint32_t)(msg->data[0] & 0x3FU) << 4U) | (uint32_t)(msg->data[1] >> 4);
      bool active = GET_BIT(msg, 47U);

      uint8_t checksum = (uint8_t)(0x01U + 0xC3U);
      for (uint8_t i = 0U; i < 7U; i++) {
        checksum += (uint8_t)msg->data[i];
      }
      if (checksum != msg->data[7]) {
        violation = true;
      }
      if (pressure > NISSAN_LEAF_MAX_BRAKE) {
        violation = true;
      }
      // bits 7:6 of d0 are unused by the stock encoder
      if ((msg->data[0] >> 6) != 0U) {
        violation = true;
      }
      // not active -> no pressure may be requested
      if (!active && (pressure != 0U)) {
        violation = true;
      }
      // never request friction braking while openpilot may not actuate
      if (!long_allowed && (active || (pressure != 0U))) {
        violation = true;
      }
    }
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static safety_config nissan_init(uint16_t param) {
  static const CanMsg NISSAN_TX_MSGS_LEAF[] = {
    {0x169, 0, 8, .check_relay = true},   // LKAS
    {0x2b1, 0, 8, .check_relay = true},   // PROPILOT_HUD
    {0x4cc, 0, 8, .check_relay = true},   // PROPILOT_HUD_INFO_MSG
    {0x239, 2, 8, .check_relay = true}    // CRUISE_THROTTLE (Leaf)
  };

  static const CanMsg NISSAN_TX_MSGS_XTRAIL[] = {
    {0x169, 0, 8, .check_relay = true},   // LKAS
    {0x2b1, 0, 8, .check_relay = true},   // PROPILOT_HUD
    {0x4cc, 0, 8, .check_relay = true},   // PROPILOT_HUD_INFO_MSG
    {0x20b, 2, 6, .check_relay = true}    // CRUISE_THROTTLE (X-Trail)
  };

  static const CanMsg NISSAN_TX_MSGS_ALTIMA[] = {
    {0x169, 0, 8, .check_relay = true},   // LKAS
    {0x2b1, 0, 8, .check_relay = true},   // PROPILOT_HUD
    {0x4cc, 0, 8, .check_relay = true},   // PROPILOT_HUD_INFO_MSG
    {0x20b, 1, 6, .check_relay = false}   // CRUISE_THROTTLE (Altima)
  };

  // Signals duplicated below due to the fact that these messages can come in on either CAN bus, depending on car model.
  static const RxCheck nissan_rx_checks[] = {
    NISSAN_COMMON_RX_CHECKS
    NISSAN_PRO_PILOT_RX_CHECKS(1)
  };

  static const RxCheck nissan_alt_eps_rx_checks[] = {
    NISSAN_COMMON_RX_CHECKS
    NISSAN_PRO_PILOT_RX_CHECKS(2)
  };

  static const RxCheck nissan_leaf_rx_checks[] = {
    NISSAN_COMMON_RX_CHECKS
  };

  // Leaf alpha longitudinal: the ADAS unit is silenced, so CRUISE_STATE no longer
  // comes from the car. openpilot emulates it (and the whole ACC), so it is no longer
  // a receiving-side requirement: the CRUISE_STATE openpilot sends is what enters and
  // exits controls, see nissan_tx_hook.
  static const RxCheck nissan_leaf_long_rx_checks[] = {
    {.msg = {{0x185, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* STEER_TORQUE_SENSOR */
    {.msg = {{0x285, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},
             {0x285, 1, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }}}, /* WHEEL_SPEEDS_REAR */
    {.msg = {{0x15c, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},
             {0x15c, 1, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},
             {0x239, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}}}, /* GAS_PEDAL */
    {.msg = {{0x454, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},
             {0x454, 1, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},
             {0x1cc, 0, 4, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}}}, /* DOORS_LIGHTS / BRAKE */
  };

  static const CanMsg NISSAN_LEAF_LONG_TX_MSGS[] = {
    {0x169, 0, 8, .check_relay = true},   // LKAS
    {0x2b1, 0, 8, .check_relay = true},   // PROPILOT_HUD
    {0x4cc, 0, 8, .check_relay = true},   // PROPILOT_HUD_INFO_MSG
    {0x30f, 0, 3, .check_relay = true},   // CRUISE_STATE (emulated ADAS)
    {0x75d, 2, 8, .check_relay = false},  // ADAS tester present (KWP, ADAS side of the harness)
    {0x180, NISSAN_LEAF_CHASSIS_BUS, 8, .check_relay = true},   // PROPULSION_FEEDBACK forward
    {0x239, NISSAN_LEAF_CHASSIS_BUS, 8, .check_relay = true},   // CRUISE_THROTTLE forward
    {0x2b0, NISSAN_LEAF_CHASSIS_BUS, 8, .check_relay = true},   // PROPULSION_REQUEST
    {0x1c3, NISSAN_LEAF_CHASSIS_BUS, 8, .check_relay = true},   // PROPILOT_BRAKE
    {0x28f, NISSAN_LEAF_CHASSIS_BUS, 5, .check_relay = true},   // ADAS_STATUS (emulated ADAS)
  };

  // EPS Location. false = V-CAN, true = C-CAN
  const uint16_t NISSAN_PARAM_ALT_EPS_BUS = 1;

  const uint16_t NISSAN_PARAM_SP_LEAF = 1;
  const uint16_t NISSAN_PARAM_SP_LEAF_LONG = 2;

  safety_setup.nissan_alt_eps = GET_FLAG(param, NISSAN_PARAM_ALT_EPS_BUS);
  const bool nissan_leaf = GET_FLAG(safety_setup.current_safety_param_sp, NISSAN_PARAM_SP_LEAF);
  safety_setup.nissan_leaf_long = GET_FLAG(safety_setup.current_safety_param_sp, NISSAN_PARAM_SP_LEAF_LONG);

  safety_config ret;
  if (nissan_leaf && safety_setup.nissan_leaf_long) {
    SET_TX_MSGS(NISSAN_LEAF_LONG_TX_MSGS, ret);
    SET_RX_CHECKS(nissan_leaf_long_rx_checks, ret);
  } else if (nissan_leaf) {
    SET_TX_MSGS(NISSAN_TX_MSGS_LEAF, ret);
    SET_RX_CHECKS(nissan_leaf_rx_checks, ret);
  } else if (safety_setup.nissan_alt_eps) {
    SET_TX_MSGS(NISSAN_TX_MSGS_ALTIMA, ret);
    SET_RX_CHECKS(nissan_alt_eps_rx_checks, ret);
  } else {
    SET_TX_MSGS(NISSAN_TX_MSGS_XTRAIL, ret);
    SET_RX_CHECKS(nissan_rx_checks, ret);
  }

  return ret;
}

static const safety_hooks nissan_hooks = {
  .init = nissan_init,
  .rx = nissan_rx_hook,
  .tx = nissan_tx_hook,
};

#endif  // SAFETY_MODES_NISSAN_H
