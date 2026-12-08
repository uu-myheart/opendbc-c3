#pragma once

#include "opendbc/safety/declarations.h"

#define TESLA_COMMON_RX_CHECKS \
  {.msg = {{0x209, 2, 8, 25U, .max_counter = 7U, .ignore_quality_flag = true}, { 0 }, { 0 }}},    /* DAS_longControl */                              \
  {.msg = {{0x2b9, 2, 8, 25U, .max_counter = 7U, .ignore_quality_flag = true}, { 0 }, { 0 }}},    /* DAS_control */                                  \
  {.msg = {{0x488, 2, 4, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* DAS_steeringControl */                          \
  {.msg = {{0x257, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* DI_speed (speed in kph) */                      \
  {.msg = {{0x155, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},                                /* ESP_B (2nd speed in kph) */                     \
  {.msg = {{0x370, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* EPAS3S_sysStatus (steering angle) */            \
  {.msg = {{0x118, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* DI_systemStatus (gas pedal) */                  \
  {.msg = {{0x145, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},                                /* ESP_status (brakes) */                          \
  {.msg = {{0x286, 0, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* DI_state (acc state) */                         \
  {.msg = {{0x311, 0, 7, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* UI_warning (blinkers, buckle switch & doors) */ \

#define TESLA_VEHICLE_BUS_ADDR_CHECK \
  {.msg = {{0x3DF, 1, 8, 2U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},    /* UI_status2 */ \

static bool tesla_fsd_14 = false;
static bool tesla_stock_aeb = false;

// Only rising edges while controls are not allowed are considered for these systems:
// TODO: Only LKAS (non-emergency) is currently supported since we've only seen it
static bool tesla_stock_lkas = false;
static bool tesla_stock_lkas_prev = false;

static uint8_t tesla_long_control_stack = 0;

// Only Summon is currently supported due to Autopark not setting Autopark state properly
static bool tesla_autopark = false;
static bool tesla_autopark_prev = false;

// Detected VEHICLE bus
extern bool tesla_has_vehicle_bus;
bool tesla_has_vehicle_bus = false;

// Configured MADS screen button finger count (0 = disabled, 3-5 = expected touch-point count)
extern uint8_t tesla_mads_screen_button_fingers;
uint8_t tesla_mads_screen_button_fingers = 0U;

// Runtime flags via USB 0xF4: bit0 = Kill Nag, bit1 = Bridge Long, bit2 = Alpha Long,
// bit3 = Bridge Lat, bit4 = custom ACC speed.
static bool tesla_nag_killer_enabled = false;
static bool tesla_fsd_long_chill = false;
static bool tesla_alpha_long_enabled = false;
static bool tesla_fsd_bridge_lat = false;
static bool custom_acc_speed_enabled = false;
static uint8_t tesla_nag_ap_state = 0xFFU;
static uint8_t tesla_nag_hands_on_require = 0xFFU;
static uint16_t tesla_nag_level2_base_raw = 0U;
static uint32_t tesla_nag_rng_state = 0U;

static uint32_t tesla_nag_random(uint32_t range) {
  if (tesla_nag_rng_state == 0U) {
    tesla_nag_rng_state = microsecond_timer_get() | 1U;
  }
  tesla_nag_rng_state ^= tesla_nag_rng_state << 13;
  tesla_nag_rng_state ^= tesla_nag_rng_state >> 17;
  tesla_nag_rng_state ^= tesla_nag_rng_state << 5;
  return tesla_nag_rng_state % range;
}

void tesla_set_nag_killer_enabled(bool enabled) {
  tesla_nag_killer_enabled = enabled;
}

void tesla_set_fsd_long_chill(bool enabled) {
  tesla_fsd_long_chill = enabled;
}

void tesla_set_alpha_long_enabled(bool enabled) {
  tesla_alpha_long_enabled = enabled;
}

void tesla_set_fsd_bridge_lat(bool enabled) {
  tesla_fsd_bridge_lat = enabled;
}

void tesla_set_custom_acc_speed_enabled(bool enabled) {
  custom_acc_speed_enabled = enabled;
}

static uint8_t tesla_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  if (msg->addr == 0x209U) {
    cnt = msg->data[1] & 0x07U;
  } else if (msg->addr == 0x2b9U) {
    // Signal: DAS_controlCounter
    cnt = msg->data[6] >> 5;
  }
  if (msg->addr == 0x488U) {
    // Signal: DAS_steeringControlCounter
    cnt = msg->data[2] & 0x0FU;
  }
  if ((msg->addr == 0x257U) || (msg->addr == 0x118U) || (msg->addr == 0x145U) || (msg->addr == 0x286U) || (msg->addr == 0x311U)) {
    // Signal: DI_speedCounter, DI_systemStatusCounter, ESP_statusCounter, DI_locStatusCounter, UI_warningCounter
    cnt = msg->data[1] & 0x0FU;
  }
  if (msg->addr == 0x155U) {
    // Signal: ESP_wheelRotationCounter
    cnt = msg->data[6] >> 4;
  }
  if (msg->addr == 0x370U) {
    // Signal: EPAS3S_sysStatusCounter
    cnt = msg->data[6] & 0x0FU;
  }
  return cnt;
}

static int _tesla_get_checksum_byte(const int addr) {
  int checksum_byte = -1;
  if (addr == 0x209) {
    checksum_byte = 0;
  } else if ((addr == 0x370) || (addr == 0x2b9) || (addr == 0x155)) {
    // Signal: EPAS3S_sysStatusChecksum, DAS_controlChecksum, ESP_wheelRotationChecksum
    checksum_byte = 7;
  }
  if (addr == 0x488) {
    // Signal: DAS_steeringControlChecksum
    checksum_byte = 3;
  }
  if ((addr == 0x257) || (addr == 0x118) || (addr == 0x145) || (addr == 0x286) || (addr == 0x311)) {
    // Signal: DI_speedChecksum, DI_systemStatusChecksum, ESP_statusChecksum, DI_locStatusChecksum, UI_warningChecksum
    checksum_byte = 0;
  }
  return checksum_byte;
}

static uint32_t tesla_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  int checksum_byte = _tesla_get_checksum_byte(msg->addr);
  if (checksum_byte != -1) {
    chksum = msg->data[checksum_byte];
  }
  return chksum;
}

static uint32_t tesla_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  int checksum_byte = _tesla_get_checksum_byte(msg->addr);

  if (checksum_byte != -1) {
    chksum = (uint8_t)((msg->addr & 0xFFU) + ((msg->addr >> 8) & 0xFFU));
    int len = GET_LEN(msg);
    for (int i = 0; i < len; i++) {
      if (i != checksum_byte) {
        chksum += msg->data[i];
      }
    }
  }
  return chksum;
}

static bool tesla_nag_inject_hook(const CANPacket_t *msg, CANPacket_t *echo, uint8_t *tx_bus) {
  const int len = GET_LEN(msg);

  // Legacy and Model 3/Y DBCs use 0x399 and 0x39B respectively.
  if ((msg->bus == 2U) && ((msg->addr == 0x399U) || (msg->addr == 0x39BU)) && (len == 8)) {
    tesla_nag_ap_state = msg->data[0] & 0x0FU;
    const uint8_t hands_on_require = (msg->data[5] >> 2) & 0x0FU;
    if ((hands_on_require == 2U) && (tesla_nag_hands_on_require != 2U)) {
      tesla_nag_level2_base_raw = 2151U + tesla_nag_random(23U);  // 1.01-1.23 Nm
    }
    tesla_nag_hands_on_require = hands_on_require;
    return false;
  }

  if (!tesla_nag_killer_enabled || (msg->bus != 0U) || (msg->addr != 0x370U) || (len != 8)) {
    return false;
  }

  const bool ap_active = (tesla_nag_ap_state >= 3U) && (tesla_nag_ap_state <= 6U);
  const uint8_t hands_on_level = (msg->data[4] >> 6) & 0x03U;
  if (!ap_active || (hands_on_level != 0U) || (tesla_nag_hands_on_require == 1U)) {
    return false;
  }

  uint16_t torque_raw;
  if (tesla_nag_hands_on_require == 2U) {
    torque_raw = (uint16_t)((int32_t)tesla_nag_level2_base_raw + (int32_t)tesla_nag_random(5U) - 2);  // Base +/- 0.02 Nm
  } else if ((tesla_nag_hands_on_require == 3U) || (tesla_nag_hands_on_require == 4U)) {
    torque_raw = 2276U + tesla_nag_random(5U);  // 2.26-2.30 Nm
  } else {
    return false;
  }

  *echo = *msg;
  echo->bus = 2U;
  echo->returned = 0U;
  echo->rejected = 0U;
  echo->data[2] = (msg->data[2] & 0xF0U) | ((torque_raw >> 8) & 0x0FU);
  echo->data[3] = torque_raw & 0xFFU;
  echo->data[4] = (msg->data[4] & 0x3FU) | 0x40U;
  echo->data[6] = (msg->data[6] & 0xF0U) | ((msg->data[6] + 1U) & 0x0FU);
  echo->data[7] = tesla_compute_checksum(echo);
  *tx_bus = 2U;
  return true;
}

static bool tesla_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == 0x155U) {
    valid = (msg->data[5] & 0x1U) == 0x1U;  // ESP_wheelSpeedsQF
  }
  if (msg->addr == 0x145U) {
    int user_brake_status = (msg->data[3] >> 5) & 0x03U;
    valid = (user_brake_status != 0) && (user_brake_status != 3);  // ESP_driverBrakeApply=NotInit_orOff, Faulty_SNA
  }
  return valid;
}

static int tesla_get_steer_ctrl_type(const int ctrl_type) {
  // Returns ANGLE_CONTROL-equivalent control type for FSD 14
  int steer_ctrl_type = ctrl_type;
  if (tesla_fsd_14) {
    if (ctrl_type == 1) {
      steer_ctrl_type = 2;
    } else if (ctrl_type == 2) {
      steer_ctrl_type = 1;
    } else {
    }
  }
  return steer_ctrl_type;
}

static void tesla_rx_hook(const CANPacket_t *msg) {
  // Steering angle: (0.1 * val) - 819.2 in deg.
  if (msg_matches(msg, 0x370U, 0U)) {
    // Store it 1/10 deg to match steering request
    const int angle_meas_new = (((msg->data[4] & 0x3FU) << 8) | msg->data[5]) - 8192U;
    update_sample(&angle_meas, angle_meas_new);

    const int hands_on_level = msg->data[4] >> 6;  // EPAS3S_handsOnLevel
    const int eac_status = msg->data[6] >> 5;  // EPAS3S_eacStatus
    const int eac_error_code = msg->data[2] >> 4;  // EPAS3S_eacErrorCode

    // Disengage on normal user override, or if high angle rate fault from user overriding extremely quickly
    steering_disengage = (hands_on_level >= 3) || ((eac_status == 0) && (eac_error_code == 9));
  }

  if (msg_matches(msg, 0x3DFU, 1U)) {
    if (tesla_mads_screen_button_fingers != 0U) {
      mads_button_press = (msg->data[3] == tesla_mads_screen_button_fingers) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    }
  }

  // Vehicle speed (DI_speed)
  if (msg_matches(msg, 0x257U, 0U)) {
    // Vehicle speed: ((val * 0.08) - 40) / MS_TO_KPH
    float speed = ((((msg->data[2] << 4) | (msg->data[1] >> 4)) * 0.08) - 40.) * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED(speed);
  }

  // 2nd vehicle speed (ESP_B)
  if (msg_matches(msg, 0x155U, 0U)) {
    // Disable controls if speeds from DI (Drive Inverter) and ESP ECUs are too far apart.
    float esp_speed = (((msg->data[6] & 0x0FU) << 6) | (msg->data[5] >> 2)) * 0.5 * KPH_TO_MS;
    speed_mismatch_check(esp_speed);
  }

  if (msg_matches(msg, 0x209U, 2U)) {
    tesla_long_control_stack = msg->data[7] >> 5;
  }

  // Gas pressed
  if (msg_matches(msg, 0x118U, 0U)) {
    gas_pressed = (msg->data[4] != 0U);
  }

  // Brake pressed
  if (msg_matches(msg, 0x145U, 0U)) {
    brake_pressed = ((msg->data[3] >> 5) & 0x03U) == 2U;
  }

  // Cruise and Autopark/Summon state
  if (msg_matches(msg, 0x286U, 0U)) {
    // Autopark state
    int autopark_state = (msg->data[3] >> 1) & 0x0FU;  // DI_autoparkState
    bool tesla_autopark_now = (autopark_state == 3) ||  // ACTIVE
                              (autopark_state == 4) ||  // COMPLETE
                              (autopark_state == 9);    // SELFPARK_STARTED

    // Only consider rising edges while controls are not allowed
    if (tesla_autopark_now && !tesla_autopark_prev && !cruise_engaged_prev) {
      tesla_autopark = true;
    }
    if (!tesla_autopark_now) {
      tesla_autopark = false;
    }
    tesla_autopark_prev = tesla_autopark_now;

    // Cruise state
    int cruise_state = (msg->data[1] >> 4) & 0x07U;
    bool cruise_engaged = (cruise_state == 2) ||  // ENABLED
                          (cruise_state == 3) ||  // STANDSTILL
                          (cruise_state == 4) ||  // OVERRIDE
                          (cruise_state == 6) ||  // PRE_FAULT
                          (cruise_state == 7);    // PRE_CANCEL
    cruise_engaged = cruise_engaged && !tesla_autopark;

    pcm_cruise_check(cruise_engaged);
  }

  if (msg_matches(msg, 0x155U, 0U)) {
    vehicle_moving = !GET_BIT(msg, 41U);  // ESP_vehicleStandstillSts
  }

  // DAS_control
  if (msg_matches(msg, 0x2b9U, 2U)) {
    // "AEB_ACTIVE"
    tesla_stock_aeb = (msg->data[2] & 0x03U) == 1U;
  }

  // DAS_steeringControl
  if (msg_matches(msg, 0x488U, 2U)) {
    int steering_control_type = msg->data[2] >> 5;  // DAS_steeringControlType
    bool tesla_stock_lkas_now = steering_control_type == tesla_get_steer_ctrl_type(2);  // "LANE_KEEP_ASSIST"

    // Only consider rising edges while controls are not allowed
    if (tesla_stock_lkas_now && !tesla_stock_lkas_prev && !(controls_allowed || controls_allowed_lateral)) {
      tesla_stock_lkas = true;
    }
    if (!tesla_stock_lkas_now) {
      tesla_stock_lkas = false;
    }
    tesla_stock_lkas_prev = tesla_stock_lkas_now;
  }
}

static bool tesla_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits TESLA_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, EPAS faults above this
    .angle_deg_to_can = 10,
    .frequency = 50U,
  };

  // NOTE: based off TESLA_MODEL_Y to match openpilot
  const AngleSteeringParams TESLA_STEERING_PARAMS = {
    .slip_factor = -0.000580374383851451,  // calc_slip_factor(VM)
    .steer_ratio = 12.,
    .wheelbase = 2.89,
  };

  const LongitudinalLimits TESLA_FSD_LONG_CHILL_LIMITS = {
    .max_accel = 450,       // 3 m/s^2
    .min_accel = 250,       // -5.0 m/s^2
    .inactive_accel = 375,  // 0. m/s^2
  };

  bool tx = true;
  bool violation = false;

  // Don't send any messages when Autopark is active
  if (tesla_autopark) {
    violation = true;
  }

  // Steering control: (0.1 * val) - 1638.35 in deg.
  if (msg->addr == 0x488U) {
    // We use 1/10 deg as a unit here
    int raw_angle_can = ((msg->data[0] & 0x7FU) << 8) | msg->data[1];
    int desired_angle = raw_angle_can - 16384;
    int steer_control_type = msg->data[2] >> 5;
    const int angle_ctrl_type = tesla_get_steer_ctrl_type(1);
    const int lkas_ctrl_type = tesla_get_steer_ctrl_type(2);
    bool steer_control_enabled = (steer_control_type == angle_ctrl_type) ||  // ANGLE_CONTROL
                                 (steer_control_type == lkas_ctrl_type);     // LANE_KEEP_ASSIST

    if (!tesla_fsd_bridge_lat &&
        steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, TESLA_STEERING_LIMITS, TESLA_STEERING_PARAMS)) {
      violation = true;
    }

    bool valid_steer_control_type = (steer_control_type == 0) ||                // NONE
                                    (steer_control_type == angle_ctrl_type) ||  // ANGLE_CONTROL
                                    (steer_control_type == lkas_ctrl_type);     // LANE_KEEP_ASSIST
    if (!valid_steer_control_type) {
      violation = true;
    }

  }

  // DAS_control: longitudinal control message
  if (msg->addr == 0x2b9U) {
    const bool bridge_stock_long = tesla_fsd_long_chill && !tesla_alpha_long_enabled;
    if (!(tesla_alpha_long_enabled || (bridge_stock_long && controls_allowed))) {
      violation = true;
    }

    // No AEB events may be sent by openpilot
    int aeb_event = msg->data[2] & 0x03U;
    if (aeb_event != 0) {
      violation = true;
    }

    // Don't send long/cancel messages when the stock AEB system is active
    if (tesla_stock_aeb) {
      violation = true;
    }

    int raw_accel_max = ((msg->data[6] & 0x1FU) << 4) | (msg->data[5] >> 4);
    int raw_accel_min = ((msg->data[5] & 0x0FU) << 5) | (msg->data[4] >> 3);
    if ((raw_accel_max < TESLA_FSD_LONG_CHILL_LIMITS.inactive_accel) &&
        (raw_accel_min < TESLA_FSD_LONG_CHILL_LIMITS.inactive_accel)) {
      violation = true;
    }
    violation |= longitudinal_accel_checks(raw_accel_max, TESLA_FSD_LONG_CHILL_LIMITS);
    violation |= longitudinal_accel_checks(raw_accel_min, TESLA_FSD_LONG_CHILL_LIMITS);
  }

  if (msg->addr == 0x209U) {
    const bool bridge_stock_long = tesla_fsd_long_chill && !tesla_alpha_long_enabled;
    if (!(bridge_stock_long && controls_allowed)) {
      violation = true;
    }

    const uint8_t long_control_stack = msg->data[7] >> 5;
    uint8_t checksum = (uint8_t)((msg->addr & 0xFFU) + ((msg->addr >> 8) & 0xFFU));
    for (int i = 1; i < 8; i++) {
      checksum += msg->data[i];
    }
    if ((long_control_stack != 3U) || (msg->data[0] != checksum) || tesla_stock_aeb) {
      violation = true;
    }
    // int raw_accel_fwd_t0 = ((msg->data[1] >> 5) | (msg->data[2] << 3)) & 0x7FFU;
    // if ((raw_accel_fwd_t0 & 0x400U) != 0U) {
    //   raw_accel_fwd_t0 -= 0x800U;
    // }
    // const int accel_fwd_t0 = (raw_accel_fwd_t0 * 12) - 216;
    // const LongitudinalLimits tesla_velocity_profile_limits = {
    //   .max_accel = 3000,
    //   .min_accel = -5004,
    //   .inactive_accel = 0,
    // };
    // violation |= longitudinal_accel_checks(accel_fwd_t0, tesla_velocity_profile_limits);
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

// Longitudinal mode matrix (normal state; AEB/AutoPark always forward with no replacement TX):
//
// +-----------+------------+----------------------+----------------------+----------------------+----------------------+----------------------+----------------------+
// | AlphaLong | BridgeLong | 2B9 FWD (inactive)   | 2B9 FWD (active)     | 209 FWD (inactive)   | 209 FWD (active)     | SP TX (inactive)     | SP TX (active)       |
// +-----------+------------+----------------------+----------------------+----------------------+----------------------+----------------------+----------------------+
// | OFF       | OFF        | forward              | forward              | forward              | forward              | none                 | none                 |
// | OFF       | ON         | forward              | block -> bridge      | forward              | block -> bridge      | none                 | bridge 2B9 + 209     |
// | ON        | OFF        | block                | block                | forward              | forward              | own 2B9 (zero accel) | own 2B9              |
// | ON        | ON         | block                | block                | forward              | forward              | own 2B9 (zero accel) | own 2B9              |
// +-----------+------------+----------------------+----------------------+----------------------+----------------------+----------------------+----------------------+
// Notes: "209" here means stack 3 only; non-stack-3 209 always forwards. Bridged 2B9/209 retain their
// independent dynamic-accel-max processing. When AlphaLong is ON, BridgeLong has no longitudinal effect.
static bool tesla_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (bus_num == 2) {
    if (custom_acc_speed_enabled && !tesla_autopark && (addr == 0x389)) {
      block_msg = true;
    }

    if (!tesla_autopark) {
      // APS_eacMonitor
      if (addr == 0x27d) {
        block_msg = true;
      }

      // DAS_steeringControl
      if (addr == 0x488) {
        // Always replace stock FSD/Autosteer lateral. FSD-Lat selects the
        // replacement angle source in CarController; stock must not reach EPS.
        block_msg = true;
      }

      const bool bridge_stock_long = tesla_fsd_long_chill && !tesla_alpha_long_enabled;
      if ((addr == 0x2b9) && !tesla_stock_aeb) {
        block_msg = tesla_alpha_long_enabled || (bridge_stock_long && controls_allowed);
      }
      if ((addr == 0x209) && (tesla_long_control_stack == 3U) && !tesla_stock_aeb) {
        block_msg = bridge_stock_long && controls_allowed;
      }
    }
  }

  return block_msg;
}

static safety_config tesla_init(uint16_t param) {
  static const CanMsg TESLA_M3_Y_LONG_TX_MSGS[] = {
    {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  // DAS_steeringControl
    {0x2b9, 0, 8, .check_relay = true, .disable_static_blocking = true},  // DAS_control
    {0x209, 0, 8, .check_relay = true, .disable_static_blocking = true},  // DAS_longControl stack 3
    {0x389, 0, 8, .check_relay = true, .disable_static_blocking = true},  // DAS_status2 custom ACC speed
    {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},  // APS_eacMonitor
    {0x370, 2, 8, .check_relay = false},                                  // EPAS3S_sysStatus counter+1 echo
    {0x3E9, 1, 8, .check_relay = false},                                  // DAS_bodyControls cancel turn
    {0x339, 1, 8, .check_relay = false},                                  // VCSEC_serviceDiagnosticRequest
  };

  const uint16_t TESLA_FLAG_FSD_14 = 2;
  tesla_fsd_14 = GET_FLAG(param, TESLA_FLAG_FSD_14);

  const uint16_t TESLA_FLAG_FSD_LONG_CHILL = 4;
  tesla_fsd_long_chill = GET_FLAG(param, TESLA_FLAG_FSD_LONG_CHILL);

  const uint16_t TESLA_PARAM_SP_VEHICLE_BUS = 1;
  const uint16_t TESLA_PARAM_SP_MADS_SCREEN_BUTTON_3_FINGER = 2;
  const uint16_t TESLA_PARAM_SP_MADS_SCREEN_BUTTON_4_FINGER = 4;
  const uint16_t TESLA_PARAM_SP_MADS_SCREEN_BUTTON_5_FINGER = 8;

  tesla_has_vehicle_bus = GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_VEHICLE_BUS);

  if (GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_MADS_SCREEN_BUTTON_3_FINGER)) {
    tesla_mads_screen_button_fingers = 3U;
  } else if (GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_MADS_SCREEN_BUTTON_4_FINGER)) {
    tesla_mads_screen_button_fingers = 4U;
  } else if (GET_FLAG(current_safety_param_sp, TESLA_PARAM_SP_MADS_SCREEN_BUTTON_5_FINGER)) {
    tesla_mads_screen_button_fingers = 5U;
  } else {
    tesla_mads_screen_button_fingers = 0U;
  }

  tesla_stock_aeb = false;
  tesla_stock_lkas = false;
  tesla_stock_lkas_prev = false;
  tesla_long_control_stack = 0;
  tesla_nag_ap_state = 0xFFU;
  tesla_nag_hands_on_require = 0xFFU;
  // we need to assume Autopark/Summon on startup since DI_state is a low freq msg.
  // this is so that we don't fault if starting while these systems are active
  tesla_autopark = true;
  tesla_autopark_prev = false;

  static RxCheck tesla_model3_y_rx_checks[] = {
    TESLA_COMMON_RX_CHECKS
  };

  static RxCheck tesla_model3_y_vehicle_bus_rx_checks[] = {
    TESLA_COMMON_RX_CHECKS
    TESLA_VEHICLE_BUS_ADDR_CHECK
  };

  safety_config ret;
  SET_TX_MSGS(TESLA_M3_Y_LONG_TX_MSGS, ret);

  if (tesla_has_vehicle_bus) {
    SET_RX_CHECKS(tesla_model3_y_vehicle_bus_rx_checks, ret);
  } else {
    SET_RX_CHECKS(tesla_model3_y_rx_checks, ret);
  }
  return ret;
}

const safety_hooks tesla_hooks = {
  .init = tesla_init,
  .rx = tesla_rx_hook,
  .tx = tesla_tx_hook,
  .fwd = tesla_fwd_hook,
  .inject = tesla_nag_inject_hook,
  .get_counter = tesla_get_counter,
  .get_checksum = tesla_get_checksum,
  .compute_checksum = tesla_compute_checksum,
  .get_quality_flag_valid = tesla_get_quality_flag_valid,
};
