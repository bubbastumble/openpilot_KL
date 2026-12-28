#pragma once

// Optional stock-ACC owner for CUSW (Cherokee KL); existing steering limits and
// stock safety words stay unchanged.
#define CHRYSLER_CUSW_AOL_GEAR_TIMEOUT_US 300000U

static bool chrysler_cusw_aol_enabled;
static bool chrysler_cusw_aol_armed;
static bool chrysler_cusw_aol_cancelled;
static bool chrysler_cusw_aol_main;
static bool chrysler_cusw_aol_drive;
static bool chrysler_cusw_aol_eps_permanent;
static bool chrysler_cusw_aol_initialized;
static bool chrysler_cusw_aol_seen[2];  // gear (0x4EE), physical buttons (0x2FA)
static uint8_t chrysler_cusw_aol_counter;
static uint32_t chrysler_cusw_aol_ts[2];
static bool chrysler_cusw_aol_button_neutral;
static bool chrysler_cusw_aol_button_held;
static bool chrysler_cusw_aol_gesture_seen;
static uint32_t chrysler_cusw_aol_gesture_ts;

static void chrysler_cusw_aol_reset(void) {
  chrysler_cusw_aol_armed = false;
  chrysler_cusw_aol_cancelled = false;
  chrysler_cusw_aol_main = false;
  chrysler_cusw_aol_drive = false;
  chrysler_cusw_aol_eps_permanent = false;
  chrysler_cusw_aol_initialized = false;
  chrysler_cusw_aol_counter = 0U;
  chrysler_cusw_aol_button_neutral = false;
  chrysler_cusw_aol_button_held = false;
  chrysler_cusw_aol_gesture_seen = false;
  chrysler_cusw_aol_gesture_ts = 0U;
  for (unsigned int i = 0U; i < 2U; i++) {
    chrysler_cusw_aol_seen[i] = false;
    chrysler_cusw_aol_ts[i] = 0U;
  }
}

static bool chrysler_cusw_aol_current(void) {
  const uint32_t now = microsecond_timer_get();
  return chrysler_cusw_aol_seen[0] && chrysler_cusw_aol_main && chrysler_cusw_aol_drive &&
    !chrysler_cusw_aol_eps_permanent && aol_rx_healthy() &&
    (safety_get_ts_elapsed(now, chrysler_cusw_aol_ts[0]) <= CHRYSLER_CUSW_AOL_GEAR_TIMEOUT_US);
}

static uint8_t chrysler_cusw_aol_request(void) {
  uint8_t request = 0U;
  const uint32_t now = microsecond_timer_get();
  if (!heartbeat_engaged || relay_malfunction) {
    chrysler_cusw_aol_armed = false;
  }
  if (heartbeat_engaged && !relay_malfunction && aol_rx_healthy() &&
      (safety_get_ts_elapsed(now, aol_host_request_ts) <= AOL_HOST_REQUEST_TIMEOUT_US)) {
    // Stock ACC remains the only longitudinal owner.
    request = aol_host_axis_mask & 1U;
    const bool gesture = chrysler_cusw_aol_gesture_seen &&
      (safety_get_ts_elapsed(now, chrysler_cusw_aol_gesture_ts) <= AOL_HOST_REQUEST_TIMEOUT_US);
    if ((request != 0U) && chrysler_cusw_aol_current() &&
        ((controls_allowed && !chrysler_cusw_aol_cancelled) || gesture)) {
      chrysler_cusw_aol_cancelled = false;
      chrysler_cusw_aol_armed = true;
      chrysler_cusw_aol_gesture_seen = false;
    }
  }
  return request;
}

static uint8_t chrysler_cusw_aol_permission(void) {
  const uint8_t request = chrysler_cusw_aol_request();
  return (!chrysler_cusw_aol_cancelled && chrysler_cusw_aol_current()) ? request : 0U;
}

static void chrysler_cusw_aol_rx(const CANPacket_t *msg) {
  if (chrysler_cusw_aol_enabled) {
    if (msg_matches(msg, 0x2ECU, 0U, 8U)) {
      // ACC_CONTROL.ACC_ACTIVE (bit 7), ACC_CONTROL.ACC_MAIN_ON (bit 6)
      if (GET_BIT(msg, 7U) && !cruise_engaged_prev) {
        chrysler_cusw_aol_cancelled = false;
      }
      chrysler_cusw_aol_main = GET_BIT(msg, 6U);
      if (!chrysler_cusw_aol_main) {
        chrysler_cusw_aol_armed = false;
        chrysler_cusw_aol_gesture_seen = false;
      }
    }
    if (msg_matches(msg, 0x1ECU, 0U, 8U)) {
      // EPS_STATUS.LKAS_FAULT (bit 17)
      chrysler_cusw_aol_eps_permanent = GET_BIT(msg, 17U);
      if (chrysler_cusw_aol_eps_permanent) {
        chrysler_cusw_aol_cancelled = true;
        chrysler_cusw_aol_armed = false;
        chrysler_cusw_aol_gesture_seen = false;
      }
    }
  }
}

static bool chrysler_cusw_aol_advance(uint8_t counter, uint32_t now) {
  const bool advanced = !chrysler_cusw_aol_initialized ||
    (counter == ((chrysler_cusw_aol_counter + 1U) & 0xFU));
  chrysler_cusw_aol_initialized = true;
  chrysler_cusw_aol_seen[1] = advanced;
  if (advanced) {
    chrysler_cusw_aol_ts[1] = now;
  }
  chrysler_cusw_aol_counter = counter;
  return advanced;
}

static void chrysler_cusw_aol_optional_rx(const CANPacket_t *msg) {
  if (chrysler_cusw_aol_enabled) {
    const uint32_t now = microsecond_timer_get();
    if (msg_matches(msg, 0x4EEU, 0U)) {
      // CUSW GEAR (0x4EE) has no checksum or counter in chrysler_cusw.dbc.
      // Validate its exact length and bound message age in chrysler_cusw_aol_current().
      const bool valid = GET_LEN(msg) == 8U;
      chrysler_cusw_aol_seen[0] = valid;
      if (!valid) {
        chrysler_cusw_aol_drive = false;
      } else {
        // GEAR.PRNDL (11|4@0+, byte 1 bits 3..0): 1=P, 2=R, 3=N, 4=D, 5=S
        const unsigned int gear = msg->data[1] & 0xFU;
        chrysler_cusw_aol_drive = (gear == 4U) || (gear == 5U);
        chrysler_cusw_aol_ts[0] = now;
      }
    }
    if (msg_matches(msg, 0x2FAU, 0U)) {
      // CRUISE_BUTTONS (0x2FA, len 3): COUNTER at 15|4@0+ (data[1] >> 4),
      // CHECKSUM at data[2]. ACC_Distance_Inc is bit 8 (data[1] & 1).
      const bool valid = (GET_LEN(msg) == 3U) &&
        (chrysler_get_checksum(msg) == chrysler_compute_checksum(msg));
      if (!valid) {
        chrysler_cusw_aol_cancelled = true;
        chrysler_cusw_aol_armed = false;
        chrysler_cusw_aol_gesture_seen = false;
        chrysler_cusw_aol_seen[1] = false;
        chrysler_cusw_aol_button_neutral = false;
      } else {
        const bool advanced = chrysler_cusw_aol_advance((uint8_t)(msg->data[1] >> 4), now);
        const bool press = ((msg->data[0] & 0xDEU) != 0U) || GET_BIT(msg, 8U);
        if (GET_BIT(msg, 0U)) {
          // CANCEL preserves an armed lateral session, never a pending button gesture.
          chrysler_cusw_aol_gesture_seen = false;
          if (!chrysler_cusw_aol_armed) {
            chrysler_cusw_aol_cancelled = true;
          }
        } else if (advanced && !press) {
          chrysler_cusw_aol_button_neutral = true;
        } else if (advanced && press && !chrysler_cusw_aol_button_held && chrysler_cusw_aol_button_neutral) {
          chrysler_cusw_aol_gesture_seen = true;
          chrysler_cusw_aol_gesture_ts = now;
          chrysler_cusw_aol_button_neutral = false;
        } else {
        }
        chrysler_cusw_aol_button_held = press;
      }
    }
  }
}

static void chrysler_cusw_aol_configure(uint16_t param) {
  chrysler_cusw_aol_reset();
  chrysler_cusw_aol_enabled = (alternative_experience == 32) && (param == 0U);
  if (chrysler_cusw_aol_enabled) {
    static const AolSafetyPolicy policy = {
      .reset = chrysler_cusw_aol_reset,
      .request_mask = chrysler_cusw_aol_request,
      .permission_mask = chrysler_cusw_aol_permission,
      .rx_invalid = chrysler_cusw_aol_reset,
    };
    aol_policy = &policy;
  }
}
