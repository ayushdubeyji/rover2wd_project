#pragma once

#include <stdint.h>

namespace NetworkFailover {

static constexpr uint32_t S3_BOOT_GRACE_MS = 4500u;
static constexpr uint32_t S3_OFFLINE_TIMEOUT_MS = 3500u;
static constexpr uint32_t WIFI_HANDSHAKE_TIMEOUT_MS = 12000u;
static constexpr uint32_t WIFI_RETRY_BACKOFF_MS = 10000u;
static constexpr uint32_t WIFI_DROP_GRACE_MS = 8000u;

enum class Phase : uint8_t {
  ESP_NOW_PRIMARY = 0,
  WIFI_CONNECTING = 1,
  WIFI_ONLINE = 2
};

enum class Action : uint8_t {
  NONE = 0,
  START_WIFI = 1,
  ON_WIFI_CONNECTED = 2,
  PARK_ESPNOW_CH1 = 3
};

struct Input {
  uint32_t now_ms = 0;
  bool wifi_configured = false;
  bool wifi_connected = false;
  bool ota_active = false;
  bool tof_uploading = false;
  bool motors_safe = true;
  uint32_t last_s3_rx_ms = 0;
};

struct State {
  Phase phase = Phase::ESP_NOW_PRIMARY;
  uint32_t connect_start_ms = 0;
  uint32_t next_retry_ms = 0;
  uint32_t wifi_lost_since_ms = 0;

  void reset() {
    phase = Phase::ESP_NOW_PRIMARY;
    connect_start_ms = 0;
    next_retry_ms = 0;
    wifi_lost_since_ms = 0;
  }

  Action step(const Input& in) {
    switch (phase) {
      case Phase::ESP_NOW_PRIMARY: {
        if (!in.wifi_configured || in.ota_active || in.tof_uploading || !in.motors_safe) {
          return Action::NONE;
        }
        if (in.now_ms < next_retry_ms) {
          return Action::NONE;
        }
        const bool s3_absent_at_boot = (in.last_s3_rx_ms == 0u) && (in.now_ms >= S3_BOOT_GRACE_MS);
        const bool s3_timed_out = (in.last_s3_rx_ms != 0u) && ((in.now_ms - in.last_s3_rx_ms) >= S3_OFFLINE_TIMEOUT_MS);
        if (s3_absent_at_boot || s3_timed_out) {
          phase = Phase::WIFI_CONNECTING;
          connect_start_ms = in.now_ms;
          wifi_lost_since_ms = 0;
          return Action::START_WIFI;
        }
        return Action::NONE;
      }

      case Phase::WIFI_CONNECTING: {
        const bool s3_active = (in.last_s3_rx_ms != 0u) && ((in.now_ms - in.last_s3_rx_ms) < S3_OFFLINE_TIMEOUT_MS);
        if ((s3_active || !in.motors_safe) && !in.ota_active) {
          phase = Phase::ESP_NOW_PRIMARY;
          wifi_lost_since_ms = 0;
          next_retry_ms = in.now_ms + (s3_active ? WIFI_RETRY_BACKOFF_MS : 2500u);
          return Action::PARK_ESPNOW_CH1;
        }
        if (in.wifi_connected) {
          phase = Phase::WIFI_ONLINE;
          wifi_lost_since_ms = 0;
          return Action::ON_WIFI_CONNECTED;
        }
        if ((in.now_ms - connect_start_ms) >= WIFI_HANDSHAKE_TIMEOUT_MS) {
          phase = Phase::ESP_NOW_PRIMARY;
          next_retry_ms = in.now_ms + WIFI_RETRY_BACKOFF_MS;
          return Action::PARK_ESPNOW_CH1;
        }
        return Action::NONE;
      }

      case Phase::WIFI_ONLINE: {
        const bool s3_active = (in.last_s3_rx_ms != 0u) && ((in.now_ms - in.last_s3_rx_ms) < S3_OFFLINE_TIMEOUT_MS);
        if (s3_active && !in.ota_active) {
          phase = Phase::ESP_NOW_PRIMARY;
          wifi_lost_since_ms = 0;
          next_retry_ms = in.now_ms + WIFI_RETRY_BACKOFF_MS;
          return Action::PARK_ESPNOW_CH1;
        }
        if (in.wifi_connected) {
          wifi_lost_since_ms = 0;
          return Action::NONE;
        }
        if (wifi_lost_since_ms == 0u) {
          wifi_lost_since_ms = in.now_ms;
          return Action::NONE;
        }
        if ((in.now_ms - wifi_lost_since_ms) >= WIFI_DROP_GRACE_MS) {
          phase = Phase::ESP_NOW_PRIMARY;
          wifi_lost_since_ms = 0;
          next_retry_ms = in.now_ms + WIFI_RETRY_BACKOFF_MS;
          return Action::PARK_ESPNOW_CH1;
        }
        return Action::NONE;
      }
    }
    return Action::NONE;
  }
};

}  // namespace NetworkFailover
