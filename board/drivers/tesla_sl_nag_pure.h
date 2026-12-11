#pragma once

#include <stdbool.h>
#include <stdint.h>

// T2CAN Mode H Rev.4-compatible waveform for Tesla EPAS torsion-bar torque.
// Raw torque uses 0.01 Nm units with raw 2050 as zero.
#define TESLA_SL_NAG_CENTER_RAW 2050U
#define TESLA_SL_NAG_RAW_MAX 0x0FFFU
#define TESLA_SL_NAG_PEAK_MIN_RAW 101U
#define TESLA_SL_NAG_PEAK_MAX_RAW 123U
#define TESLA_SL_NAG_CORRECTION_MIN_RAW 55U
#define TESLA_SL_NAG_CORRECTION_MAX_RAW 95U
#define TESLA_SL_NAG_CARRIER_MIN_RAW 10U
#define TESLA_SL_NAG_CARRIER_MAX_RAW 60U
#define TESLA_SL_NAG_STOCK_DEADBAND_RAW 5U
#define TESLA_SL_NAG_WAIT_MIN_MS 900U
#define TESLA_SL_NAG_WAIT_MAX_MS 3000U
#define TESLA_SL_NAG_RAMP_IN_MIN_MS 260U
#define TESLA_SL_NAG_RAMP_IN_MAX_MS 520U
#define TESLA_SL_NAG_INTERACT_MIN_MS 700U
#define TESLA_SL_NAG_INTERACT_MAX_MS 1300U
#define TESLA_SL_NAG_RAMP_OUT_MIN_MS 320U
#define TESLA_SL_NAG_RAMP_OUT_MAX_MS 680U
#define TESLA_SL_NAG_REFRACTORY_MIN_MS 500U
#define TESLA_SL_NAG_REFRACTORY_MAX_MS 1500U
#define TESLA_SL_NAG_MOVE_CONFIRM_MS 300U
#define TESLA_SL_NAG_MOVE_THRESHOLD_KPH_X100 64
#define TESLA_SL_NAG_STOP_THRESHOLD_KPH_X100 16
#define TESLA_SL_NAG_NEGATIVE_BIAS_PCT 80U
#define TESLA_SL_NAG_CORRECTION_PROBABILITY_PCT 30U

typedef enum {
  TESLA_SL_NAG_IDLE = 0,
  TESLA_SL_NAG_WAIT = 1,
  TESLA_SL_NAG_RAMP_IN = 2,
  TESLA_SL_NAG_INTERACT = 3,
  TESLA_SL_NAG_RAMP_OUT = 4,
  TESLA_SL_NAG_REFRACTORY = 5,
  TESLA_SL_NAG_PAUSED = 6,
} TeslaSlNagPhase;

typedef enum {
  TESLA_SL_NAG_BLOCK_NONE = 0,
  TESLA_SL_NAG_BLOCK_RUN_GATE = 1,
  TESLA_SL_NAG_BLOCK_SPEED_STALE = 2,
  TESLA_SL_NAG_BLOCK_STOPPED = 3,
  TESLA_SL_NAG_BLOCK_MOVE_CONFIRMING = 4,
} TeslaSlNagBlockReason;

typedef enum {
  TESLA_SL_NAG_EVENT_NONE = 0,
  TESLA_SL_NAG_EVENT_SIMPLE = 1,
  TESLA_SL_NAG_EVENT_CORRECTION = 2,
} TeslaSlNagEventType;

typedef struct {
  uint32_t wait_ms;
  uint32_t ramp_in_ms;
  uint32_t interact_ms;
  uint32_t ramp_out_ms;
  uint32_t refractory_ms;
  uint16_t peak_raw;
  uint16_t correction_raw;
  int8_t direction;
  uint8_t type;
} TeslaSlNagEvent;

typedef struct {
  uint8_t phase;
  bool moving_confirmed;
  bool move_candidate_active;
  bool event_valid;
  bool ramp_out_target_valid;
  uint32_t move_candidate_start_ms;
  uint32_t phase_start_ms;
  uint32_t event_rng_state;
  uint32_t carrier_rng_state;
  int8_t previous_direction;
  uint16_t ramp_baseline_raw;
  uint16_t ramp_out_target_raw;
  uint16_t output_raw;
  uint16_t last_carrier_raw;
  TeslaSlNagEvent event;
} TeslaSlNagState;

typedef struct {
  bool inject;
  bool ho_override_valid;
  uint8_t ho_level;
  uint8_t block_reason;
  uint16_t raw;
} TeslaSlNagStepResult;

static inline uint32_t tesla_sl_nag_sanitize_seed(uint32_t seed) {
  return seed == 0U ? 0x6D2B79F5U : seed;
}

static inline uint32_t tesla_sl_nag_next_random(uint32_t *state) {
  uint32_t x = tesla_sl_nag_sanitize_seed(*state);
  x ^= x << 13U;
  x ^= x >> 17U;
  x ^= x << 5U;
  *state = tesla_sl_nag_sanitize_seed(x);
  return *state;
}

static inline uint32_t tesla_sl_nag_range(uint32_t *state, uint32_t lo, uint32_t hi) {
  if (hi < lo) {
    const uint32_t tmp = lo;
    lo = hi;
    hi = tmp;
  }
  const uint32_t span = hi - lo + 1U;
  return lo + (span == 0U ? 0U : (tesla_sl_nag_next_random(state) % span));
}

static inline uint16_t tesla_sl_nag_clamp_raw(int32_t raw) {
  if (raw < 0) return 0U;
  if (raw > (int32_t)TESLA_SL_NAG_RAW_MAX) return TESLA_SL_NAG_RAW_MAX;
  return (uint16_t)raw;
}

static inline uint32_t tesla_sl_nag_progress_q15(uint32_t elapsed, uint32_t duration) {
  if (duration == 0U || elapsed >= duration) return 32768U;
  // Event durations are only a few seconds, so 32-bit math is sufficient.
  return (elapsed * 32768U) / duration;
}

static inline uint32_t tesla_sl_nag_smoothstep_q15(uint32_t x) {
  if (x >= 32768U) return 32768U;
  const uint64_t x2 = ((uint64_t)x * x + 16384U) >> 15U;
  const uint32_t three_minus_two_x = 98304U - (2U * x);
  uint64_t y = (x2 * three_minus_two_x + 16384U) >> 15U;
  if (y > 32768U) y = 32768U;
  return (uint32_t)y;
}

static inline uint16_t tesla_sl_nag_lerp_raw(uint16_t a, uint16_t b, uint32_t q15) {
  if (q15 >= 32768U) return b;
  const int32_t delta = (int32_t)b - (int32_t)a;
  const int64_t scaled = (int64_t)delta * (int64_t)q15;
  const int32_t rounded = scaled >= 0
      ? (int32_t)((scaled + 16384) / 32768)
      : (int32_t)((scaled - 16384) / 32768);
  return tesla_sl_nag_clamp_raw((int32_t)a + rounded);
}

static inline void tesla_sl_nag_clear_runtime(TeslaSlNagState *state) {
  state->phase = TESLA_SL_NAG_IDLE;
  state->moving_confirmed = false;
  state->move_candidate_active = false;
  state->event_valid = false;
  state->ramp_out_target_valid = false;
  state->move_candidate_start_ms = 0U;
  state->phase_start_ms = 0U;
  state->previous_direction = 0;
  state->ramp_baseline_raw = TESLA_SL_NAG_CENTER_RAW;
  state->ramp_out_target_raw = TESLA_SL_NAG_CENTER_RAW;
  state->output_raw = TESLA_SL_NAG_CENTER_RAW;
  state->last_carrier_raw = 0U;
  state->event = (TeslaSlNagEvent){0};
}

static inline void tesla_sl_nag_init(TeslaSlNagState *state, uint32_t seed) {
  *state = (TeslaSlNagState){0};
  state->event_rng_state = tesla_sl_nag_sanitize_seed(seed);
  state->carrier_rng_state = tesla_sl_nag_sanitize_seed(seed ^ 0x52345634U);
  tesla_sl_nag_clear_runtime(state);
}

static inline void tesla_sl_nag_pause(TeslaSlNagState *state) {
  tesla_sl_nag_clear_runtime(state);
  state->phase = TESLA_SL_NAG_PAUSED;
}

static inline void tesla_sl_nag_generate_event(TeslaSlNagState *state) {
  TeslaSlNagEvent *event = &state->event;
  event->wait_ms = tesla_sl_nag_range(
      &state->event_rng_state, TESLA_SL_NAG_WAIT_MIN_MS, TESLA_SL_NAG_WAIT_MAX_MS);
  event->ramp_in_ms = tesla_sl_nag_range(
      &state->event_rng_state, TESLA_SL_NAG_RAMP_IN_MIN_MS, TESLA_SL_NAG_RAMP_IN_MAX_MS);
  event->interact_ms = tesla_sl_nag_range(
      &state->event_rng_state, TESLA_SL_NAG_INTERACT_MIN_MS, TESLA_SL_NAG_INTERACT_MAX_MS);
  event->ramp_out_ms = tesla_sl_nag_range(
      &state->event_rng_state, TESLA_SL_NAG_RAMP_OUT_MIN_MS, TESLA_SL_NAG_RAMP_OUT_MAX_MS);
  event->refractory_ms = tesla_sl_nag_range(
      &state->event_rng_state, TESLA_SL_NAG_REFRACTORY_MIN_MS, TESLA_SL_NAG_REFRACTORY_MAX_MS);
  event->peak_raw = (uint16_t)tesla_sl_nag_range(
      &state->event_rng_state, TESLA_SL_NAG_PEAK_MIN_RAW, TESLA_SL_NAG_PEAK_MAX_RAW);
  event->correction_raw = (uint16_t)tesla_sl_nag_range(
      &state->event_rng_state, TESLA_SL_NAG_CORRECTION_MIN_RAW, TESLA_SL_NAG_CORRECTION_MAX_RAW);

  const uint32_t direction_roll = tesla_sl_nag_range(&state->event_rng_state, 0U, 99U);
  event->direction = direction_roll < TESLA_SL_NAG_NEGATIVE_BIAS_PCT ? -1 : 1;
  state->previous_direction = event->direction;

  const uint32_t type_roll = tesla_sl_nag_range(&state->event_rng_state, 0U, 99U);
  event->type = type_roll < TESLA_SL_NAG_CORRECTION_PROBABILITY_PCT
      ? TESLA_SL_NAG_EVENT_CORRECTION
      : TESLA_SL_NAG_EVENT_SIMPLE;
}

static inline void tesla_sl_nag_begin_wait(TeslaSlNagState *state, uint32_t now_ms) {
  tesla_sl_nag_generate_event(state);
  state->event_valid = true;
  state->phase = TESLA_SL_NAG_WAIT;
  state->phase_start_ms = now_ms;
}

static inline uint16_t tesla_sl_nag_primary_target_raw(const TeslaSlNagEvent *event) {
  return tesla_sl_nag_clamp_raw(
      (int32_t)TESLA_SL_NAG_CENTER_RAW + (int32_t)event->direction * (int32_t)event->peak_raw);
}

static inline uint16_t tesla_sl_nag_correction_target_raw(const TeslaSlNagEvent *event) {
  return tesla_sl_nag_clamp_raw(
      (int32_t)TESLA_SL_NAG_CENTER_RAW - (int32_t)event->direction * (int32_t)event->correction_raw);
}

static inline uint16_t tesla_sl_nag_final_event_raw(const TeslaSlNagEvent *event) {
  return event->type == TESLA_SL_NAG_EVENT_CORRECTION
      ? tesla_sl_nag_correction_target_raw(event)
      : tesla_sl_nag_primary_target_raw(event);
}

static inline uint16_t tesla_sl_nag_carrier_output(TeslaSlNagState *state, uint16_t source_raw) {
  state->last_carrier_raw = (uint16_t)tesla_sl_nag_range(
      &state->carrier_rng_state, TESLA_SL_NAG_CARRIER_MIN_RAW, TESLA_SL_NAG_CARRIER_MAX_RAW);

  const int32_t stock_signed = (int32_t)source_raw - (int32_t)TESLA_SL_NAG_CENTER_RAW;
  const int32_t stock_abs = stock_signed < 0 ? -stock_signed : stock_signed;
  if (stock_abs <= (int32_t)TESLA_SL_NAG_STOCK_DEADBAND_RAW) return source_raw;

  const int32_t magnitude = stock_abs + (int32_t)state->last_carrier_raw;
  const int32_t opposite_signed = stock_signed > 0 ? -magnitude : magnitude;
  return tesla_sl_nag_clamp_raw((int32_t)TESLA_SL_NAG_CENTER_RAW + opposite_signed);
}

static inline bool tesla_sl_nag_motion_allows(
    TeslaSlNagState *state,
    uint32_t now_ms,
    bool speed_valid,
    bool speed_fresh,
    uint16_t speed_raw,
    uint8_t *block_reason) {
  if (!speed_valid || !speed_fresh) {
    tesla_sl_nag_pause(state);
    *block_reason = TESLA_SL_NAG_BLOCK_SPEED_STALE;
    return false;
  }

  const int32_t speed_kph_x100 = (int32_t)speed_raw * 8 - 4000;
  if (state->moving_confirmed) {
    if (speed_kph_x100 <= TESLA_SL_NAG_STOP_THRESHOLD_KPH_X100) {
      tesla_sl_nag_pause(state);
      *block_reason = TESLA_SL_NAG_BLOCK_STOPPED;
      return false;
    }
    *block_reason = TESLA_SL_NAG_BLOCK_NONE;
    return true;
  }

  if (speed_kph_x100 >= TESLA_SL_NAG_MOVE_THRESHOLD_KPH_X100) {
    if (!state->move_candidate_active) {
      state->move_candidate_active = true;
      state->move_candidate_start_ms = now_ms;
    }
    if ((uint32_t)(now_ms - state->move_candidate_start_ms) >= TESLA_SL_NAG_MOVE_CONFIRM_MS) {
      state->moving_confirmed = true;
      state->move_candidate_active = false;
      state->phase = TESLA_SL_NAG_IDLE;
      *block_reason = TESLA_SL_NAG_BLOCK_NONE;
      return true;
    }
    state->phase = TESLA_SL_NAG_PAUSED;
    *block_reason = TESLA_SL_NAG_BLOCK_MOVE_CONFIRMING;
    return false;
  }

  state->move_candidate_active = false;
  state->move_candidate_start_ms = 0U;
  tesla_sl_nag_pause(state);
  *block_reason = TESLA_SL_NAG_BLOCK_STOPPED;
  return false;
}

static inline TeslaSlNagStepResult tesla_sl_nag_step(
    TeslaSlNagState *state,
    uint32_t now_ms,
    uint16_t source_raw,
    bool run_allowed,
    bool speed_valid,
    bool speed_fresh,
    uint16_t speed_raw) {
  TeslaSlNagStepResult result = {
      .inject = false,
      .ho_override_valid = false,
      .ho_level = 0U,
      .block_reason = TESLA_SL_NAG_BLOCK_NONE,
      .raw = source_raw,
  };

  if (!run_allowed) {
    tesla_sl_nag_clear_runtime(state);
    result.block_reason = TESLA_SL_NAG_BLOCK_RUN_GATE;
    return result;
  }

  uint8_t motion_block = TESLA_SL_NAG_BLOCK_NONE;
  if (!tesla_sl_nag_motion_allows(
          state, now_ms, speed_valid, speed_fresh, speed_raw, &motion_block)) {
    result.block_reason = motion_block;
    return result;
  }

  if (state->phase == TESLA_SL_NAG_IDLE ||
      state->phase == TESLA_SL_NAG_PAUSED ||
      !state->event_valid) {
    tesla_sl_nag_begin_wait(state, now_ms);
  }

  for (uint8_t transitions = 0U; transitions < 8U; transitions++) {
    const uint32_t elapsed = (uint32_t)(now_ms - state->phase_start_ms);
    uint32_t duration = 0U;
    switch (state->phase) {
      case TESLA_SL_NAG_WAIT: duration = state->event.wait_ms; break;
      case TESLA_SL_NAG_RAMP_IN: duration = state->event.ramp_in_ms; break;
      case TESLA_SL_NAG_INTERACT: duration = state->event.interact_ms; break;
      case TESLA_SL_NAG_RAMP_OUT: duration = state->event.ramp_out_ms; break;
      case TESLA_SL_NAG_REFRACTORY: duration = state->event.refractory_ms; break;
      default: duration = 0U; break;
    }
    if (duration == 0U || elapsed < duration) break;

    state->phase_start_ms += duration;
    if (state->phase == TESLA_SL_NAG_WAIT) {
      state->phase = TESLA_SL_NAG_RAMP_IN;
      state->ramp_baseline_raw = state->output_raw != 0U ? state->output_raw : source_raw;
    } else if (state->phase == TESLA_SL_NAG_RAMP_IN) {
      state->phase = TESLA_SL_NAG_INTERACT;
    } else if (state->phase == TESLA_SL_NAG_INTERACT) {
      state->phase = TESLA_SL_NAG_RAMP_OUT;
      state->ramp_out_target_raw = tesla_sl_nag_carrier_output(state, source_raw);
      state->ramp_out_target_valid = true;
    } else if (state->phase == TESLA_SL_NAG_RAMP_OUT) {
      state->phase = TESLA_SL_NAG_REFRACTORY;
      state->ramp_out_target_valid = false;
    } else if (state->phase == TESLA_SL_NAG_REFRACTORY) {
      tesla_sl_nag_begin_wait(state, state->phase_start_ms);
    } else {
      break;
    }
  }

  const uint32_t elapsed = (uint32_t)(now_ms - state->phase_start_ms);
  uint16_t raw = source_raw;

  if (state->phase == TESLA_SL_NAG_WAIT || state->phase == TESLA_SL_NAG_REFRACTORY) {
    raw = tesla_sl_nag_carrier_output(state, source_raw);
  } else if (state->phase == TESLA_SL_NAG_RAMP_IN) {
    const uint32_t progress = tesla_sl_nag_smoothstep_q15(
        tesla_sl_nag_progress_q15(elapsed, state->event.ramp_in_ms));
    raw = tesla_sl_nag_lerp_raw(
        state->ramp_baseline_raw, tesla_sl_nag_primary_target_raw(&state->event), progress);
  } else if (state->phase == TESLA_SL_NAG_INTERACT) {
    const uint16_t primary = tesla_sl_nag_primary_target_raw(&state->event);
    if (state->event.type != TESLA_SL_NAG_EVENT_CORRECTION) {
      raw = primary;
    } else {
      const uint32_t correction_start = (state->event.interact_ms * 65U) / 100U;
      if (elapsed <= correction_start || correction_start >= state->event.interact_ms) {
        raw = primary;
      } else {
        const uint32_t correction_elapsed = elapsed - correction_start;
        const uint32_t correction_duration = state->event.interact_ms - correction_start;
        const uint32_t progress = tesla_sl_nag_smoothstep_q15(
            tesla_sl_nag_progress_q15(correction_elapsed, correction_duration));
        raw = tesla_sl_nag_lerp_raw(
            primary, tesla_sl_nag_correction_target_raw(&state->event), progress);
      }
    }
  } else if (state->phase == TESLA_SL_NAG_RAMP_OUT) {
    const uint32_t progress = tesla_sl_nag_smoothstep_q15(
        tesla_sl_nag_progress_q15(elapsed, state->event.ramp_out_ms));
    const uint16_t target = state->ramp_out_target_valid
        ? state->ramp_out_target_raw
        : source_raw;
    raw = tesla_sl_nag_lerp_raw(tesla_sl_nag_final_event_raw(&state->event), target, progress);
  }

  state->output_raw = raw;
  result.inject = true;
  result.raw = raw;

  // Match Kill Nag: every frame changed by SL Nag carries HO1. All blocked
  // paths return before this point, leaving the original HO field untouched.
  result.ho_override_valid = true;
  result.ho_level = 1U;

  return result;
}
