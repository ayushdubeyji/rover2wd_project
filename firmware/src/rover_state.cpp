#include "rover_state.h"

#include <string.h>

#include "wifi_config.h"

namespace {

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

RoverArbitration::ArbiterState g_arb;
SharedCore1Metrics g_metrics;
SharedNetworkStatus g_net;
bool g_serial_binary_active = false;
uint8_t g_brownout_level = 0u;

}  // namespace

namespace RoverState {

void init() {
  portENTER_CRITICAL(&g_mux);
#ifdef ROVER_BENCH_TEST_BOOT
  g_arb.init(true, ROVER_DEFAULT_S3_MAC);
#else
  g_arb.init(false, ROVER_DEFAULT_S3_MAC);
#endif
  g_serial_binary_active = false;

  memset(&g_metrics, 0, sizeof(g_metrics));
  g_metrics.active_mode = g_arb.cmd.requested_mode;
  g_metrics.tof_resolution = ROVER2WD_TOF_CELLS_8X8;
  g_metrics.quat_w = 1.0f;
  g_metrics.battery_mv = RoverConfig::DEFAULT_BATTERY_MV;
  g_metrics.battery_pct = 70;
  for (size_t i = 0; i < 64; ++i) {
    g_metrics.tof_mm[i] = ROVER2WD_TOF_INVALID_MM;
  }
  g_metrics.min_front_mm = ROVER2WD_TOF_INVALID_MM;
  g_metrics.left_clear_mm = ROVER2WD_TOF_INVALID_MM;
  g_metrics.right_clear_mm = ROVER2WD_TOF_INVALID_MM;
  g_metrics.rear_mm = ROVER2WD_TOF_INVALID_MM;
  g_metrics.side_left_mm = ROVER2WD_TOF_INVALID_MM;
  g_metrics.side_right_mm = ROVER2WD_TOF_INVALID_MM;
  g_metrics.aux_sensor_mask = 0;
  g_metrics.aux_cliff_mask = 0;

  memset(&g_net, 0, sizeof(g_net));
  g_net.wifi_channel = 1;
  portEXIT_CRITICAL(&g_mux);
}

void applyPcCmd(const PcToRoverCmd& cmd, uint32_t now_ms) {
  portENTER_CRITICAL(&g_mux);
  g_arb.applyPcCmd(cmd, now_ms);
  portEXIT_CRITICAL(&g_mux);
}

void applyPcTuning(const PcToRoverTuning& tuning) {
  portENTER_CRITICAL(&g_mux);
  g_arb.applyPcTuning(tuning);
  portEXIT_CRITICAL(&g_mux);
}

void applyS3Cmd(const S3ToRoverCmd& cmd, const uint8_t src_mac[6], uint32_t now_ms) {
  portENTER_CRITICAL(&g_mux);
  g_arb.applyS3Cmd(cmd, src_mac, now_ms);
  portEXIT_CRITICAL(&g_mux);
}

void forceEstop() {
  portENTER_CRITICAL(&g_mux);
  g_arb.forceEstop();
  portEXIT_CRITICAL(&g_mux);
}

SharedCommandState getCommand() {
  SharedCommandState out;
  portENTER_CRITICAL(&g_mux);
  out = g_arb.cmd;
  portEXIT_CRITICAL(&g_mux);
  return out;
}

SharedTuningState getTuning() {
  SharedTuningState out;
  portENTER_CRITICAL(&g_mux);
  out = g_arb.tuning;
  portEXIT_CRITICAL(&g_mux);
  return out;
}

void publishCore1Metrics(const SharedCore1Metrics& metrics) {
  portENTER_CRITICAL(&g_mux);
  g_metrics = metrics;
  portEXIT_CRITICAL(&g_mux);
}

SharedCore1Metrics getCore1Metrics() {
  SharedCore1Metrics out;
  portENTER_CRITICAL(&g_mux);
  out = g_metrics;
  portEXIT_CRITICAL(&g_mux);
  return out;
}

void publishNetworkStatus(const SharedNetworkStatus& net) {
  portENTER_CRITICAL(&g_mux);
  g_net = net;
  portEXIT_CRITICAL(&g_mux);
}

SharedNetworkStatus getNetworkStatus() {
  SharedNetworkStatus out;
  portENTER_CRITICAL(&g_mux);
  out = g_net;
  portEXIT_CRITICAL(&g_mux);
  return out;
}

void setSerialBinaryActive(bool active) {
  portENTER_CRITICAL(&g_mux);
  g_serial_binary_active = active;
  portEXIT_CRITICAL(&g_mux);
}

bool isSerialBinaryActive() {
  bool out;
  portENTER_CRITICAL(&g_mux);
  out = g_serial_binary_active;
  portEXIT_CRITICAL(&g_mux);
  return out;
}

void getS3PeerMac(uint8_t out_mac[6]) {
  portENTER_CRITICAL(&g_mux);
  memcpy(out_mac, g_arb.tuning.s3_peer_mac, 6);
  portEXIT_CRITICAL(&g_mux);
}

bool isMacNonZero(const uint8_t mac[6]) {
  return RoverArbitration::isMacNonZero(mac);
}

void setBrownoutLevel(uint8_t level) {
  portENTER_CRITICAL(&g_mux);
  g_brownout_level = (level > 4u) ? 4u : level;
  portEXIT_CRITICAL(&g_mux);
}

void raiseBrownoutLevel(uint8_t max_level) {
  const uint8_t cap = (max_level > 4u) ? 4u : max_level;
  portENTER_CRITICAL(&g_mux);
  if (g_brownout_level < cap) {
    ++g_brownout_level;
  }
  portEXIT_CRITICAL(&g_mux);
}

uint8_t getBrownoutLevel() {
  uint8_t out;
  portENTER_CRITICAL(&g_mux);
  out = g_brownout_level;
  portEXIT_CRITICAL(&g_mux);
  return out;
}

void decayBrownoutLevel() {
  portENTER_CRITICAL(&g_mux);
  if (g_brownout_level > 0u) {
    --g_brownout_level;
  }
  portEXIT_CRITICAL(&g_mux);
}

}  // namespace RoverState
