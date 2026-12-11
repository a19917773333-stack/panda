#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "board/drivers/tesla_sl_nag_pure.h"

#define TESLA_SL_NAG_FEATURE_FLAG (1U << 5U)
#define TESLA_SL_NAG_AP_STATE_BUS 2U
#define TESLA_SL_NAG_SPEED_BUS 0U
#define TESLA_SL_NAG_AP_STATE_STALE_US 500000U
#define TESLA_SL_NAG_SPEED_STALE_US 1000000U
#define TESLA_SL_NAG_ECHO_WINDOW_MS 20U

static TeslaSlNagState tesla_sl_nag_state;
static bool tesla_sl_nag_initialized = false;
static uint8_t tesla_sl_nag_ap_state = 0xFFU;
static uint8_t tesla_sl_nag_hands_on_require = 0xFFU;
static uint32_t tesla_sl_nag_ap_state_time = 0U;
static uint16_t tesla_sl_nag_speed_raw = 0U;
static bool tesla_sl_nag_speed_valid = false;
static uint32_t tesla_sl_nag_speed_time = 0U;

static bool tesla_sl_nag_last_tx_valid = false;
static uint32_t tesla_sl_nag_last_tx_ms = 0U;
static uint8_t tesla_sl_nag_last_tx_data[8] = {0};

static inline uint32_t tesla_sl_nag_now_ms(void) {
  return microsecond_timer_get() / 1000U;
}

static inline bool tesla_sl_nag_is_fresh(
    uint32_t now_us, uint32_t timestamp_us, uint32_t stale_us) {
  return timestamp_us != 0U && get_ts_elapsed(now_us, timestamp_us) <= stale_us;
}

static void tesla_sl_nag_reset_state(void) {
  tesla_sl_nag_ap_state = 0xFFU;
  tesla_sl_nag_hands_on_require = 0xFFU;
  tesla_sl_nag_ap_state_time = 0U;
  tesla_sl_nag_speed_raw = 0U;
  tesla_sl_nag_speed_valid = false;
  tesla_sl_nag_speed_time = 0U;
  tesla_sl_nag_last_tx_valid = false;
  tesla_sl_nag_last_tx_ms = 0U;
  (void)memset(tesla_sl_nag_last_tx_data, 0, sizeof(tesla_sl_nag_last_tx_data));
  if (tesla_sl_nag_initialized) {
    tesla_sl_nag_clear_runtime(&tesla_sl_nag_state);
  }
}

static void tesla_sl_nag_ensure_initialized(void) {
  if (!tesla_sl_nag_initialized) {
    tesla_sl_nag_init(&tesla_sl_nag_state, microsecond_timer_get() | 1U);
    tesla_sl_nag_initialized = true;
  }
}

static void tesla_sl_nag_update_state(const CANPacket_t *msg, uint8_t bus_number) {
  if ((current_safety_mode != SAFETY_TESLA) || msg->extended || msg->fd) {
    return;
  }

  const uint32_t now_us = microsecond_timer_get();
  if ((bus_number == TESLA_SL_NAG_AP_STATE_BUS) &&
      ((msg->addr == 0x399U) || (msg->addr == 0x39BU)) &&
      (GET_LEN(msg) == 8U)) {
    tesla_sl_nag_ap_state = msg->data[0] & 0x0FU;
    tesla_sl_nag_hands_on_require = (uint8_t)((msg->data[5] >> 2U) & 0x0FU);
    tesla_sl_nag_ap_state_time = now_us;
  } else if ((bus_number == TESLA_SL_NAG_SPEED_BUS) &&
             (msg->addr == 0x257U) && (GET_LEN(msg) >= 3U)) {
    const uint16_t raw = (uint16_t)(((uint16_t)(msg->data[1] >> 4U) & 0x0FU) |
                                    ((uint16_t)msg->data[2] << 4U));
    tesla_sl_nag_speed_valid = raw != 0x0FFFU;
    if (tesla_sl_nag_speed_valid) {
      tesla_sl_nag_speed_raw = raw;
    }
    tesla_sl_nag_speed_time = now_us;
  }
}

static bool tesla_sl_nag_is_self_echo(const CANPacket_t *msg, uint32_t now_ms) {
  if (!tesla_sl_nag_last_tx_valid ||
      get_ts_elapsed(now_ms, tesla_sl_nag_last_tx_ms) > TESLA_SL_NAG_ECHO_WINDOW_MS) {
    return false;
  }
  return memcmp(msg->data, tesla_sl_nag_last_tx_data, 8U) == 0;
}

static void tesla_sl_nag_record_tx(const CANPacket_t *msg, uint32_t now_ms) {
  tesla_sl_nag_last_tx_valid = true;
  tesla_sl_nag_last_tx_ms = now_ms;
  (void)memcpy(tesla_sl_nag_last_tx_data, msg->data, sizeof(tesla_sl_nag_last_tx_data));
}

static bool tesla_sl_nag_inject_frame(
    CANPacket_t *msg, uint8_t bus_number, int bus_fwd_num) {
  if ((current_safety_mode != SAFETY_TESLA) ||
      ((tesla_feature_flags & TESLA_SL_NAG_FEATURE_FLAG) == 0U)) {
    if (tesla_sl_nag_initialized) tesla_sl_nag_clear_runtime(&tesla_sl_nag_state);
    return false;
  }

  if ((bus_number != 0U) || (bus_fwd_num != 2) || (msg->addr != 0x370U) ||
      (GET_LEN(msg) != 8U) || msg->extended || msg->fd) {
    return false;
  }

  const uint32_t now_us = microsecond_timer_get();
  const uint32_t now_ms = now_us / 1000U;
  if (tesla_sl_nag_is_self_echo(msg, now_ms)) return false;

  const uint8_t hands_on_level = (uint8_t)((msg->data[4] >> 6U) & 0x03U);
  const uint8_t eac_status = (uint8_t)((msg->data[6] >> 5U) & 0x07U);
  const uint8_t eac_error_code = (uint8_t)((msg->data[2] >> 4U) & 0x0FU);
  const uint16_t source_raw = (uint16_t)(((uint16_t)(msg->data[2] & 0x0FU) << 8U) |
                                         (uint16_t)msg->data[3]);
  const int32_t source_delta = (int32_t)source_raw - (int32_t)TESLA_SL_NAG_CENTER_RAW;
  const int32_t source_torque = source_delta < 0 ? -source_delta : source_delta;
  // Do not touch a frame that already reports a Tesla steering-disengage condition.
  const bool factory_steer_disengage = (source_torque > 500) ||
                                      ((eac_status == 0U) && (eac_error_code == 9U));
  const bool ap_state_fresh = tesla_sl_nag_is_fresh(
      now_us, tesla_sl_nag_ap_state_time, TESLA_SL_NAG_AP_STATE_STALE_US);
  const bool speed_fresh = tesla_sl_nag_is_fresh(
      now_us, tesla_sl_nag_speed_time, TESLA_SL_NAG_SPEED_STALE_US);
  const bool ap_active = (tesla_sl_nag_ap_state >= 3U) && (tesla_sl_nag_ap_state <= 6U);
  const bool run_allowed = heartbeat_engaged && ap_state_fresh && ap_active &&
                           (tesla_sl_nag_hands_on_require != 1U);

  if (!run_allowed || (hands_on_level != 0U) || factory_steer_disengage ||
      (source_torque > (int32_t)TESLA_SL_NAG_SOURCE_LIMIT_RAW)) {
    if (tesla_sl_nag_initialized) tesla_sl_nag_clear_runtime(&tesla_sl_nag_state);
    return false;
  }

  tesla_sl_nag_ensure_initialized();
  const TeslaSlNagStepResult result = tesla_sl_nag_step(
      &tesla_sl_nag_state, now_ms, source_raw, true,
      tesla_sl_nag_speed_valid, speed_fresh, tesla_sl_nag_speed_raw);
  if (!result.inject) return false;

  msg->data[2] = (uint8_t)((msg->data[2] & 0xF0U) | ((result.raw >> 8U) & 0x0FU));
  msg->data[3] = (uint8_t)(result.raw & 0xFFU);
  if (result.ho_override_valid) {
    msg->data[4] = (uint8_t)((msg->data[4] & 0x3FU) |
                             (1U << 6U));
  }
  msg->data[6] = (uint8_t)((msg->data[6] & 0xF0U) |
                           (((msg->data[6] & 0x0FU) + 1U) & 0x0FU));
  uint8_t checksum = 0x73U;
  for (uint8_t i = 0U; i < 7U; i++) {
    checksum += msg->data[i];
  }
  msg->data[7] = checksum;

  tesla_sl_nag_record_tx(msg, now_ms);
  return true;
}
