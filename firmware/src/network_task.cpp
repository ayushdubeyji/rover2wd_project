#include "network_task.h"

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <string.h>

#include "network_failover.h"
#include "protocol.h"
#include "rover_pins_config.h"
#include "rover_state.h"
#include "tof_manager.h"
#include "wifi_config.h"

namespace {

bool g_espnow_ready = false;
bool g_ota_in_progress = false;
bool g_serial_pc_active = false;
uint32_t g_telem_seq = 0;
uint16_t g_pc_aux_seq = 0;
volatile uint32_t g_serial_rx_packets = 0;
volatile uint32_t g_last_s3_rx_ms = 0;

#if ROVER_ENABLE_WIFI
WiFiUDP g_udp;
WebServer g_http(80);
IPAddress g_pc_ip(0, 0, 0, 0);
bool g_has_pc_ip = false;
bool g_services_started = false;
bool g_http_ota_ok = false;
volatile uint32_t g_udp_rx_packets = 0;
uint32_t g_last_udp_rx_ms = 0;
#else
constexpr uint32_t g_udp_rx_packets = 0;
#endif

uint16_t g_s3_telem_seq = 0;
uint16_t g_s3_grid_seq = 0;
volatile uint32_t g_espnow_rx_packets = 0;
volatile bool g_force_immediate_s3_reply = false;

uint8_t g_registered_peer_mac[6] = {0, 0, 0, 0, 0, 0};
static const uint8_t kBroadcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t g_espnow_home_ch = 1;
volatile uint8_t g_pending_espnow_ch = 0;

void persistEspNowHomeCh(uint8_t ch) {
  if (ch < 1u || ch > 13u) return;
  if (ch == g_espnow_home_ch) return;
  g_espnow_home_ch = ch;
  Preferences p;
  if (p.begin("r2wd_net", false)) {
    p.putUChar("esp_ch", ch);
    p.end();
  }
}

int16_t clampI16(float v) {
  if (v < -32767.0f) return -32767;
  if (v > 32767.0f) return 32767;
  return static_cast<int16_t>(lroundf(v));
}

uint8_t getActiveWifiChannel() {
  uint8_t primary = 1;
  wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
  if (esp_wifi_get_channel(&primary, &second) == ESP_OK && primary >= 1 && primary <= 14) {
    return primary;
  }
  const int32_t ch = WiFi.channel();
  if (ch >= 1 && ch <= 14) {
    return static_cast<uint8_t>(ch);
  }
  return 1;
}

#if ROVER_ENABLE_WIFI
bool isWifiConfigured() {
  return (strlen(ROVER_WIFI_SSID) > 0) && (strcmp(ROVER_WIFI_SSID, "YOUR_WIFI_SSID") != 0);
}

void addCorsHeaders() {
  g_http.sendHeader("Access-Control-Allow-Origin", "*");
  g_http.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  g_http.sendHeader("Access-Control-Allow-Headers", "Content-Type, X-Requested-With");
}

void handleOptionsCors() {
  addCorsHeaders();
  g_http.send(204);
}

void handleStatusGet() {
  addCorsHeaders();
  const SharedCore1Metrics m = RoverState::getCore1Metrics();
  const SharedNetworkStatus net = RoverState::getNetworkStatus();
  uint8_t s3_mac[6];
  RoverState::getS3PeerMac(s3_mac);

  char mac_str[20];
  snprintf(mac_str, sizeof(mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
           s3_mac[0], s3_mac[1], s3_mac[2], s3_mac[3], s3_mac[4], s3_mac[5]);

  const IPAddress ip = WiFi.localIP();
  char json[640];
  snprintf(json,
           sizeof(json),
           "{\"ok\":true,\"hostname\":\"%s\",\"ip\":\"%u.%u.%u.%u\",\"wifi_connected\":%s,"
           "\"wifi_channel\":%u,\"rssi\":%d,\"uptime_ms\":%lu,\"mode\":%u,\"status_flags\":%u,"
           "\"tof_resolution\":%u,\"min_front_mm\":%u,\"left_clear_mm\":%u,\"right_clear_mm\":%u,"
           "\"odom_x_m\":%.3f,\"odom_y_m\":%.3f,\"odom_yaw_rad\":%.3f,"
           "\"enc_left\":%ld,\"enc_right\":%ld,\"battery_mv\":%u,"
           "\"imu_addr\":\"0x%02X\",\"mag_addr\":\"0x%02X\","
           "\"espnow_ready\":%s,\"s3_peer_mac\":\"%s\",\"udp_rx\":%lu,\"espnow_rx\":%lu}",
           ROVER_MDNS_HOSTNAME,
           ip[0], ip[1], ip[2], ip[3],
           net.wifi_connected ? "true" : "false",
           net.wifi_channel,
           net.wifi_rssi,
           static_cast<unsigned long>(millis()),
           m.active_mode,
           m.status_flags,
           m.tof_resolution,
           m.min_front_mm,
           m.left_clear_mm,
           m.right_clear_mm,
           m.odom_x_m,
           m.odom_y_m,
           m.odom_yaw_rad,
           static_cast<long>(m.enc_left_ticks),
           static_cast<long>(m.enc_right_ticks),
           m.battery_mv,
           m.imu_i2c_addr,
           m.mag_i2c_addr,
           net.espnow_ready ? "true" : "false",
           mac_str,
           static_cast<unsigned long>(net.udp_rx_packets),
           static_cast<unsigned long>(net.espnow_rx_packets));

  g_http.send(200, "application/json", json);
}

bool dispatchPcPacket(const uint8_t* buf, size_t read_len, uint32_t now_ms);
void buildPcTelemetryPacket(const SharedCore1Metrics& m, uint8_t wifi_ch, uint32_t now_ms, RoverToPcTelemetry& pkt);
void buildPcAuxPacket(const SharedCore1Metrics& m, RoverToAuxSensors& pkt);

void setupHttpServer() {
  g_http.on("/status", HTTP_OPTIONS, handleOptionsCors);
  g_http.on("/status", HTTP_GET, handleStatusGet);
  g_http.on("/telemetry.bin", HTTP_OPTIONS, handleOptionsCors);
  g_http.on("/telemetry.bin", HTTP_GET, []() {
    addCorsHeaders();
    g_http.sendHeader("Cache-Control", "no-store");
    const SharedCore1Metrics m = RoverState::getCore1Metrics();
    const uint8_t wifi_ch = getActiveWifiChannel();
    const uint32_t now_ms = millis();
    uint8_t buf[sizeof(RoverToPcTelemetry) + sizeof(RoverToAuxSensors)];
    RoverToPcTelemetry telem;
    buildPcTelemetryPacket(m, wifi_ch, now_ms, telem);
    RoverToAuxSensors aux;
    buildPcAuxPacket(m, aux);
    memcpy(buf, &telem, sizeof(telem));
    memcpy(buf + sizeof(telem), &aux, sizeof(aux));
    g_http.send_P(200, "application/octet-stream", reinterpret_cast<const char*>(buf), sizeof(buf));
  });
  g_http.on("/cmd", HTTP_OPTIONS, handleOptionsCors);
  g_http.on("/cmd", HTTP_POST, []() {
    addCorsHeaders();
    const String& body = g_http.arg("plain");
    const uint32_t now_ms = millis();
    const bool ok = dispatchPcPacket(reinterpret_cast<const uint8_t*>(body.c_str()), body.length(), now_ms);
    if (ok) {
      g_last_udp_rx_ms = now_ms;
    }
    g_http.send(ok ? 200 : 400, "application/json", ok ? "{\"ok\":true}" : "{\"ok\":false}");
  });
  g_http.on("/update", HTTP_OPTIONS, handleOptionsCors);
  g_http.on(
      "/update",
      HTTP_POST,
      []() {
        addCorsHeaders();
        const bool ok = g_http_ota_ok && !Update.hasError();
        g_http.send(ok ? 200 : 500,
                    "application/json",
                    ok ? "{\"ok\":true,\"rebooting\":true}" : "{\"ok\":false,\"error\":\"ota_failed\"}");
        g_ota_in_progress = false;
        if (ok) {
          delay(250);
          ESP.restart();
        }
      },
      []() {
        HTTPUpload& upload = g_http.upload();
        if (upload.status == UPLOAD_FILE_START) {
          g_ota_in_progress = true;
          g_http_ota_ok = false;
          RoverState::forceEstop();
          Update.begin(UPDATE_SIZE_UNKNOWN);
        } else if (upload.status == UPLOAD_FILE_WRITE) {
          if (!Update.hasError()) {
            Update.write(upload.buf, upload.currentSize);
          }
        } else if (upload.status == UPLOAD_FILE_END) {
          if (Update.end(true)) {
            g_http_ota_ok = true;
          }
        } else if (upload.status == UPLOAD_FILE_ABORTED) {
          Update.abort();
          g_ota_in_progress = false;
        }
      });
  g_http.onNotFound([]() {
    addCorsHeaders();
    g_http.send(404, "application/json", "{\"ok\":false,\"error\":\"not_found\"}");
  });
}
#endif

void onEspNowRecv(const esp_now_recv_info_t* recv_info, const uint8_t* data, int len) {
  if (recv_info == nullptr || data == nullptr || len != static_cast<int>(sizeof(S3ToRoverCmd))) {
    return;
  }
  S3ToRoverCmd pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (pkt.magic != ROVER2WD_ESPNOW_MAGIC || pkt.pkt_type != PKT_ESPNOW_S3_CMD) {
    return;
  }
  const uint16_t expected_crc = rover2wd_crc16(data, sizeof(S3ToRoverCmd) - sizeof(uint16_t));
  if (expected_crc != pkt.crc16) {
    return;
  }
  const uint32_t rx_ms = millis();
  g_espnow_rx_packets = g_espnow_rx_packets + 1u;
  g_last_s3_rx_ms = rx_ms;
  g_force_immediate_s3_reply = true;
  if (pkt.wifi_channel_hint >= 1u && pkt.wifi_channel_hint <= 13u) {
    g_pending_espnow_ch = pkt.wifi_channel_hint;
  }
  RoverState::applyS3Cmd(pkt, recv_info->src_addr, rx_ms);
}

void syncEspNowPeer() {
  if (!g_espnow_ready) {
    return;
  }
  uint8_t target_mac[6];
  RoverState::getS3PeerMac(target_mac);
  if (!RoverState::isMacNonZero(target_mac)) {
    return;
  }
  if (memcmp(target_mac, g_registered_peer_mac, 6) == 0 && esp_now_is_peer_exist(target_mac)) {
    return;
  }
  if (RoverState::isMacNonZero(g_registered_peer_mac) && esp_now_is_peer_exist(g_registered_peer_mac)) {
    esp_now_del_peer(g_registered_peer_mac);
  }
  esp_now_peer_info_t peer_info;
  memset(&peer_info, 0, sizeof(peer_info));
  memcpy(peer_info.peer_addr, target_mac, 6);
  peer_info.channel = 0;
  peer_info.ifidx = WIFI_IF_STA;
  peer_info.encrypt = false;
  if (esp_now_add_peer(&peer_info) == ESP_OK) {
    memcpy(g_registered_peer_mac, target_mac, 6);
  }
}

bool dispatchPcPacket(const uint8_t* buf, size_t read_len, uint32_t now_ms) {
  if (read_len < 4u) return false;
  if (buf[0] != ROVER2WD_SOF0 || buf[1] != ROVER2WD_SOF1 || buf[3] != ROVER2WD_PROTO_VERSION) {
    return false;
  }
  const uint8_t pkt_type = buf[2];
  if (pkt_type == PKT_PC_TO_ROVER_CMD && read_len >= sizeof(PcToRoverCmd)) {
    PcToRoverCmd cmd;
    memcpy(&cmd, buf, sizeof(cmd));
    const uint16_t calc_crc = rover2wd_crc16(buf, sizeof(PcToRoverCmd) - sizeof(uint16_t));
    if (calc_crc == cmd.crc16) {
      RoverState::applyPcCmd(cmd, now_ms);
      return true;
    }
  } else if (pkt_type == PKT_PC_TO_ROVER_TUNING && read_len >= sizeof(PcToRoverTuning)) {
    PcToRoverTuning tuning;
    memcpy(&tuning, buf, sizeof(tuning));
    const uint16_t calc_crc = rover2wd_crc16(buf, sizeof(PcToRoverTuning) - sizeof(uint16_t));
    if (calc_crc == tuning.crc16) {
      RoverState::applyPcTuning(tuning);
      return true;
    }
  }
  return false;
}

void buildPcTelemetryPacket(const SharedCore1Metrics& m, uint8_t wifi_ch, uint32_t now_ms, RoverToPcTelemetry& pkt) {
  memset(&pkt, 0, sizeof(pkt));
  pkt.sof0 = ROVER2WD_SOF0;
  pkt.sof1 = ROVER2WD_SOF1;
  pkt.pkt_type = PKT_ROVER_TO_PC_TELEM;
  pkt.version = ROVER2WD_PROTO_VERSION;
  pkt.seq = g_telem_seq++;
  pkt.timestamp_ms = now_ms;
  pkt.mode = m.active_mode;
  pkt.status_flags = m.status_flags;
  pkt.wifi_channel = wifi_ch;
  pkt.tof_resolution = m.tof_resolution;
  pkt.odom_x_m = m.odom_x_m;
  pkt.odom_y_m = m.odom_y_m;
  pkt.odom_yaw_rad = m.odom_yaw_rad;
  pkt.linear_vel_mps = m.linear_vel_mps;
  pkt.angular_vel_radps = m.angular_vel_radps;
  pkt.enc_left_ticks = m.enc_left_ticks;
  pkt.enc_right_ticks = m.enc_right_ticks;
  pkt.pwm_left_permille = m.pwm_left_permille;
  pkt.pwm_right_permille = m.pwm_right_permille;
  pkt.quat_w = m.quat_w;
  pkt.quat_x = m.quat_x;
  pkt.quat_y = m.quat_y;
  pkt.quat_z = m.quat_z;
  pkt.gyro_x_radps = m.gyro_x_radps;
  pkt.gyro_y_radps = m.gyro_y_radps;
  pkt.gyro_z_radps = m.gyro_z_radps;
  pkt.accel_x_mps2 = m.accel_x_mps2;
  pkt.accel_y_mps2 = m.accel_y_mps2;
  pkt.accel_z_mps2 = m.accel_z_mps2;
  pkt.battery_mv = m.battery_mv;
  pkt.imu_i2c_addr = m.imu_i2c_addr;
  pkt.mag_i2c_addr = m.mag_i2c_addr;
  memcpy(pkt.tof_mm, m.tof_mm, sizeof(pkt.tof_mm));
  pkt.crc16 = rover2wd_crc16(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - sizeof(uint16_t));
}

void buildPcAuxPacket(const SharedCore1Metrics& m, RoverToAuxSensors& pkt) {
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic = ROVER2WD_SOF0;
  pkt.pkt_type = PKT_ROVER_TO_PC_AUX;
  pkt.seq = g_pc_aux_seq++;
  pkt.rear_mm = m.rear_mm;
  pkt.side_left_mm = m.side_left_mm;
  pkt.side_right_mm = m.side_right_mm;
  pkt.sensor_mask = m.aux_sensor_mask;
  pkt.cliff_mask = m.aux_cliff_mask;
  pkt.crc16 = rover2wd_crc16(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - sizeof(uint16_t));
}

void processSerialRx(uint32_t now_ms) {
  static uint8_t s_rx_buf[96];
  static size_t s_rx_len = 0;

  int budget = 128;
  while (Serial.available() > 0 && budget-- > 0) {
    const int b = Serial.read();
    if (b < 0) break;
    if (s_rx_len >= sizeof(s_rx_buf)) {
      memmove(s_rx_buf, s_rx_buf + 1, sizeof(s_rx_buf) - 1);
      s_rx_len = sizeof(s_rx_buf) - 1;
    }
    s_rx_buf[s_rx_len++] = static_cast<uint8_t>(b);

    while (s_rx_len >= 4u) {
      if (s_rx_buf[0] != ROVER2WD_SOF0) {
        size_t skip = 1u;
        while (skip < s_rx_len && s_rx_buf[skip] != ROVER2WD_SOF0) ++skip;
        s_rx_len -= skip;
        if (s_rx_len > 0u) memmove(s_rx_buf, s_rx_buf + skip, s_rx_len);
        continue;
      }
      if (s_rx_buf[1] != ROVER2WD_SOF1) {
        s_rx_len -= 1u;
        if (s_rx_len > 0u) memmove(s_rx_buf, s_rx_buf + 1u, s_rx_len);
        continue;
      }
      if (s_rx_buf[3] != ROVER2WD_PROTO_VERSION) {
        s_rx_len -= 1u;
        if (s_rx_len > 0u) memmove(s_rx_buf, s_rx_buf + 1u, s_rx_len);
        continue;
      }
      size_t need = 0u;
      if (s_rx_buf[2] == PKT_PC_TO_ROVER_CMD) need = sizeof(PcToRoverCmd);
      else if (s_rx_buf[2] == PKT_PC_TO_ROVER_TUNING) need = sizeof(PcToRoverTuning);
      else {
        s_rx_len -= 1u;
        if (s_rx_len > 0u) memmove(s_rx_buf, s_rx_buf + 1u, s_rx_len);
        continue;
      }
      if (s_rx_len < need) {
        break;
      }
      if (dispatchPcPacket(s_rx_buf, need, now_ms)) {
        g_serial_pc_active = true;
        RoverState::setSerialBinaryActive(true);
        g_serial_rx_packets = g_serial_rx_packets + 1u;
        s_rx_len -= need;
        if (s_rx_len > 0u) memmove(s_rx_buf, s_rx_buf + need, s_rx_len);
      } else {
        s_rx_len -= 1u;
        if (s_rx_len > 0u) memmove(s_rx_buf, s_rx_buf + 1u, s_rx_len);
      }
    }
  }
}

void sendSerialPcTelemetry(const SharedCore1Metrics& m, uint8_t wifi_ch, uint32_t now_ms) {
  if (Serial.availableForWrite() < static_cast<int>(sizeof(RoverToPcTelemetry))) {
    return;
  }
  RoverToPcTelemetry pkt;
  buildPcTelemetryPacket(m, wifi_ch, now_ms, pkt);
  Serial.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
}

void sendSerialPcAuxSensors(const SharedCore1Metrics& m) {
  if (Serial.availableForWrite() < static_cast<int>(sizeof(RoverToAuxSensors))) {
    return;
  }
  RoverToAuxSensors pkt;
  buildPcAuxPacket(m, pkt);
  Serial.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
}

#if ROVER_ENABLE_WIFI
void processUdpRx(uint32_t now_ms) {
  uint8_t buf[128];
  for (int iter = 0; iter < 8; ++iter) {
    const int pkt_len = g_udp.parsePacket();
    if (pkt_len <= 0) {
      break;
    }
    const int read_len = g_udp.read(buf, static_cast<int>(sizeof(buf)));
    if (read_len > 0 && dispatchPcPacket(buf, static_cast<size_t>(read_len), now_ms)) {
      g_pc_ip = g_udp.remoteIP();
      g_has_pc_ip = true;
      g_last_udp_rx_ms = now_ms;
      g_udp_rx_packets = g_udp_rx_packets + 1u;
    }
  }
}

void sendPcTelemetry(const SharedCore1Metrics& m, uint8_t wifi_ch, uint32_t now_ms, IPAddress dest_ip) {
  RoverToPcTelemetry pkt;
  buildPcTelemetryPacket(m, wifi_ch, now_ms, pkt);
  if (g_udp.beginPacket(dest_ip, ROVER2WD_UDP_TELEM_PORT) == 1) {
    g_udp.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
    g_udp.endPacket();
  }
}
#endif

void sendS3Telemetry(const SharedCore1Metrics& m, uint8_t wifi_ch, bool also_broadcast) {
  if (!g_espnow_ready) {
    return;
  }
  const bool has_peer = RoverState::isMacNonZero(g_registered_peer_mac);
  if (!has_peer && !also_broadcast) {
    return;
  }

  RoverToS3Telemetry pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic = ROVER2WD_ESPNOW_MAGIC;
  pkt.pkt_type = PKT_ESPNOW_ROVER_TELEM;
  pkt.seq = g_s3_telem_seq++;
  pkt.x_mm = static_cast<int32_t>(lroundf(m.odom_x_m * 1000.0f));
  pkt.y_mm = static_cast<int32_t>(lroundf(m.odom_y_m * 1000.0f));
  pkt.yaw_cdeg = clampI16(m.odom_yaw_rad * 5729.57795f);
  pkt.mode = m.active_mode;
  pkt.wifi_channel = wifi_ch;
  pkt.status_flags = m.status_flags;
  pkt.battery_pct = m.battery_pct;
  pkt.battery_mv = m.battery_mv;
  pkt.linear_vel_mms = clampI16(m.linear_vel_mps * 1000.0f);
  pkt.angular_vel_dps10 = clampI16(m.angular_vel_radps * 572.957795f);
  pkt.min_front_mm = m.min_front_mm;
  pkt.left_clear_mm = m.left_clear_mm;
  pkt.right_clear_mm = m.right_clear_mm;
  pkt.crc16 = rover2wd_crc16(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - sizeof(uint16_t));

  if (has_peer) {
    esp_now_send(g_registered_peer_mac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
  }
  if (also_broadcast) {
    esp_now_send(kBroadcastMac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
  }
}

void sendS3TofGrid(const SharedCore1Metrics& m, bool also_broadcast) {
  if (!g_espnow_ready) {
    return;
  }
  const bool has_peer = RoverState::isMacNonZero(g_registered_peer_mac);
  if (!has_peer && !also_broadcast) {
    return;
  }
  RoverToS3TofGrid pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic = ROVER2WD_ESPNOW_MAGIC;
  pkt.pkt_type = PKT_ESPNOW_ROVER_TOF_GRID;
  pkt.seq = g_s3_grid_seq++;
  pkt.resolution = m.tof_resolution;
  pkt.imu_i2c_addr = m.imu_i2c_addr;
  pkt.mag_i2c_addr = m.mag_i2c_addr;

  uint8_t dev_cnt = 0;
  for (int b = 0; b < 16; ++b) {
    uint8_t v = m.i2c_found_bitmap[b];
    while (v) {
      dev_cnt += (v & 1u);
      v >>= 1;
    }
  }
  pkt.i2c_dev_count = static_cast<uint8_t>((dev_cnt & 0x3Fu) | TofManager::getDiagFlags());
  pkt.enc_left_ticks_lo = static_cast<int16_t>(m.enc_left_ticks & 0xFFFF);
  pkt.enc_right_ticks_lo = static_cast<int16_t>(m.enc_right_ticks & 0xFFFF);

  const float sinp = 2.0f * (m.quat_w * m.quat_y - m.quat_z * m.quat_x);
  const float pitch_rad = (fabsf(sinp) >= 1.0f) ? copysignf(1.5707963f, sinp) : asinf(sinp);
  const float roll_rad = atan2f(2.0f * (m.quat_w * m.quat_x + m.quat_y * m.quat_z),
                                1.0f - 2.0f * (m.quat_x * m.quat_x + m.quat_y * m.quat_y));
  pkt.pitch_cdeg = clampI16(pitch_rad * 5729.57795f);
  pkt.roll_cdeg = clampI16(roll_rad * 5729.57795f);

  for (int i = 0; i < 64; ++i) {
    const uint16_t d = m.tof_mm[i];
    if (d >= ROVER2WD_TOF_INVALID_MM) {
      pkt.cells_2cm[i] = 255u;
    } else {
      const uint32_t c2 = (static_cast<uint32_t>(d) + 10u) / 20u;
      pkt.cells_2cm[i] = static_cast<uint8_t>(c2 > 200u ? 200u : c2);
    }
  }
  pkt.crc16 = rover2wd_crc16(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - sizeof(uint16_t));
  if (has_peer) {
    esp_now_send(g_registered_peer_mac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
  }
  if (also_broadcast) {
    esp_now_send(kBroadcastMac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
  }
}

void sendS3AuxSensors(const SharedCore1Metrics& m, bool also_broadcast) {
  if (!g_espnow_ready) {
    return;
  }
  const bool has_peer = RoverState::isMacNonZero(g_registered_peer_mac);
  if (!has_peer && !also_broadcast) {
    return;
  }
  static uint16_t s_aux_seq = 0;
  RoverToAuxSensors pkt;
  memset(&pkt, 0, sizeof(pkt));
  pkt.magic = ROVER2WD_ESPNOW_MAGIC;
  pkt.pkt_type = PKT_ESPNOW_ROVER_AUX;
  pkt.seq = s_aux_seq++;
  pkt.rear_mm = m.rear_mm;
  pkt.side_left_mm = m.side_left_mm;
  pkt.side_right_mm = m.side_right_mm;
  pkt.sensor_mask = m.aux_sensor_mask;
  pkt.cliff_mask = m.aux_cliff_mask;
  pkt.crc16 = rover2wd_crc16(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - sizeof(uint16_t));
  if (has_peer) {
    esp_now_send(g_registered_peer_mac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
  }
  if (also_broadcast) {
    esp_now_send(kBroadcastMac, reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
  }
}

#if ROVER_ENABLE_WIFI
void sendPcAuxSensors(const SharedCore1Metrics& m, IPAddress dest_ip) {
  RoverToAuxSensors pkt;
  buildPcAuxPacket(m, pkt);
  if (g_udp.beginPacket(dest_ip, ROVER2WD_UDP_TELEM_PORT) == 1) {
    g_udp.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
    g_udp.endPacket();
  }
}

void startNetworkServicesOnce() {
  if (g_services_started) {
    return;
  }
  g_services_started = true;

  if (MDNS.begin(ROVER_MDNS_HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("rover2wd", "udp", ROVER2WD_UDP_CMD_PORT);
  }

  g_udp.begin(ROVER2WD_UDP_CMD_PORT);

  ArduinoOTA.setHostname(ROVER_MDNS_HOSTNAME);
  ArduinoOTA.onStart([]() {
    g_ota_in_progress = true;
    RoverState::forceEstop();
  });
  ArduinoOTA.onEnd([]() {
    g_ota_in_progress = false;
  });
  ArduinoOTA.onError([](ota_error_t) {
    g_ota_in_progress = false;
  });
  ArduinoOTA.begin();

  setupHttpServer();
  g_http.begin();
}
#endif

void clampWifiTxPowerLow() {
  WiFi.setTxPower(WIFI_POWER_11dBm);
  esp_wifi_set_max_tx_power(44);  // 44 * 0.25 dBm = 11.0 dBm hard ceiling
}

void parkEspNowOnCh(uint8_t ch) {
  if (ch < 1u || ch > 13u) ch = 1u;
  WiFi.setAutoReconnect(false);
  esp_wifi_scan_stop();
  esp_wifi_disconnect();
  WiFi.disconnect(false, false);
  delay(40);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  clampWifiTxPowerLow();
  g_last_udp_rx_ms = 0;
  g_has_pc_ip = false;
  g_force_immediate_s3_reply = true;
}

void core0TaskEntry(void*) {
  {
    Preferences p;
    if (p.begin("r2wd_net", true)) {
      const uint8_t saved = p.getUChar("esp_ch", 1u);
      p.end();
      if (saved >= 1u && saved <= 13u) g_espnow_home_ch = saved;
    }
  }
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  clampWifiTxPowerLow();
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.setHostname(ROVER_MDNS_HOSTNAME);

  parkEspNowOnCh(g_espnow_home_ch);
#if ROVER_ENABLE_WIFI
  if (isWifiConfigured()) {
    Serial.printf("[NET] Booted on ESP-NOW Ch %u; Wi-Fi '%s' auto-failover armed when S3 offline\n",
                  g_espnow_home_ch, ROVER_WIFI_SSID);
  } else {
    Serial.printf("[NET] Wi-Fi not configured -> ESP-NOW locked on Ch %u\n", g_espnow_home_ch);
  }
#else
  Serial.printf("[NET] Wi-Fi OFF -> pure ESP-NOW locked on Ch %u\n", g_espnow_home_ch);
#endif

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
    esp_now_peer_info_t bcast_peer;
    memset(&bcast_peer, 0, sizeof(bcast_peer));
    memcpy(bcast_peer.peer_addr, kBroadcastMac, 6);
    bcast_peer.channel = 0;
    bcast_peer.ifidx = WIFI_IF_STA;
    bcast_peer.encrypt = false;
    esp_now_add_peer(&bcast_peer);
    g_espnow_ready = true;
  }
  Serial.printf("[NET] ESP-NOW=%u Ch=%u MAC=%s\n",
                g_espnow_ready ? 1u : 0u,
                getActiveWifiChannel(),
                WiFi.macAddress().c_str());
  Serial.flush();

#if ROVER_ENABLE_WIFI
  bool prev_wifi_connected = false;
  uint32_t last_pc_telem_ms = 0;
  uint32_t last_pc_aux_ms = 0;
  uint32_t last_bcast_telem_ms = 0;
  uint32_t last_bcast_aux_ms = 0;
  uint32_t last_global_bcast_ms = 0;
  NetworkFailover::State failover;
  failover.reset();
#endif
  uint32_t last_serial_telem_ms = 0;
  uint32_t last_serial_aux_ms = 0;
  uint32_t last_s3_telem_ms = 0;
  uint32_t last_s3_bcast_ms = 0;
  uint32_t last_s3_grid_ms = 0;
  uint32_t last_s3_aux_ms = 0;
  uint32_t last_espnow_any_tx_ms = 0;
  uint32_t last_probe_hop_ms = 0;
  uint8_t probe_step = 0;

  for (;;) {
    const uint32_t now_ms = millis();
    if (!g_ota_in_progress) {
      processSerialRx(now_ms);
    }
    const SharedCore1Metrics m = RoverState::getCore1Metrics();

    const uint8_t hint_ch = g_pending_espnow_ch;
    if (hint_ch >= 1u && hint_ch <= 13u) {
      g_pending_espnow_ch = 0;
      persistEspNowHomeCh(hint_ch);
#if ROVER_ENABLE_WIFI
      if (failover.phase == NetworkFailover::Phase::ESP_NOW_PRIMARY) {
        if (getActiveWifiChannel() != hint_ch) {
          esp_wifi_set_promiscuous(true);
          esp_wifi_set_channel(hint_ch, WIFI_SECOND_CHAN_NONE);
          esp_wifi_set_promiscuous(false);
        }
      }
#endif
    }

#if ROVER_ENABLE_WIFI
    const bool wifi_connected = (WiFi.status() == WL_CONNECTED);

    NetworkFailover::Input fin{};
    fin.now_ms = now_ms;
    fin.wifi_configured = isWifiConfigured();
    fin.wifi_connected = wifi_connected;
    fin.ota_active = g_ota_in_progress;
    fin.tof_uploading = TofManager::isUploading();
    fin.motors_safe = (abs(static_cast<int>(m.pwm_left_permille)) <= 340) &&
                      (abs(static_cast<int>(m.pwm_right_permille)) <= 340);
    fin.last_s3_rx_ms = g_last_s3_rx_ms;

    const NetworkFailover::Action action = failover.step(fin);
    if (action == NetworkFailover::Action::START_WIFI) {
      WiFi.setAutoReconnect(false);
      clampWifiTxPowerLow();
      WiFi.begin(ROVER_WIFI_SSID, ROVER_WIFI_PASSWORD);
      clampWifiTxPowerLow();
      Serial.printf("[NET] S3 offline -> auto-connecting Wi-Fi '%s'...\n", ROVER_WIFI_SSID);
    } else if (action == NetworkFailover::Action::ON_WIFI_CONNECTED) {
      WiFi.setAutoReconnect(true);
      clampWifiTxPowerLow();
      startNetworkServicesOnce();
      persistEspNowHomeCh(getActiveWifiChannel());
      const IPAddress ip = WiFi.localIP();
      Serial.printf("[NET] Wi-Fi connected! SSID='%s' IP=%u.%u.%u.%u Ch=%u RSSI=%d\n",
                    ROVER_WIFI_SSID, ip[0], ip[1], ip[2], ip[3],
                    getActiveWifiChannel(), WiFi.RSSI());
    } else if (action == NetworkFailover::Action::PARK_ESPNOW_CH1) {
      parkEspNowOnCh(g_espnow_home_ch);
      prev_wifi_connected = false;
      Serial.printf("[NET] S3 online / Wi-Fi dropped -> Wi-Fi OFF, ESP-NOW Ch %u\n", g_espnow_home_ch);
    }

    const bool s3_unlinked_now = (g_last_s3_rx_ms == 0u) || ((now_ms - g_last_s3_rx_ms) >= 1200u);
    if (failover.phase == NetworkFailover::Phase::ESP_NOW_PRIMARY && s3_unlinked_now && !g_ota_in_progress && (now_ms - last_probe_hop_ms) >= 190u) {
      last_probe_hop_ms = now_ms;
      const uint8_t prio[5] = {g_espnow_home_ch, 1u, 3u, 6u, 11u};
      uint8_t next_ch = prio[probe_step % 6u];
      if ((probe_step % 6u) == 5u) {
        next_ch = static_cast<uint8_t>(((probe_step / 6u) % 13u) + 1u);
      }
      ++probe_step;
      if (next_ch >= 1u && next_ch <= 13u && getActiveWifiChannel() != next_ch) {
        esp_wifi_set_promiscuous(true);
        esp_wifi_set_channel(next_ch, WIFI_SECOND_CHAN_NONE);
        esp_wifi_set_promiscuous(false);
        g_force_immediate_s3_reply = true;
      }
    }

    const bool wifi_allowed = (failover.phase == NetworkFailover::Phase::WIFI_ONLINE);
    if (wifi_allowed && wifi_connected && !prev_wifi_connected && action != NetworkFailover::Action::ON_WIFI_CONNECTED) {
      WiFi.setAutoReconnect(true);
      clampWifiTxPowerLow();
      startNetworkServicesOnce();
      persistEspNowHomeCh(getActiveWifiChannel());
      const IPAddress ip = WiFi.localIP();
      Serial.printf("[NET] Wi-Fi reconnected! SSID='%s' IP=%u.%u.%u.%u Ch=%u RSSI=%d\n",
                    ROVER_WIFI_SSID, ip[0], ip[1], ip[2], ip[3],
                    getActiveWifiChannel(), WiFi.RSSI());
    }
    prev_wifi_connected = wifi_allowed && wifi_connected;

    if (wifi_allowed && wifi_connected) {
      startNetworkServicesOnce();
      ArduinoOTA.handle();
      g_http.handleClient();
      if (!g_ota_in_progress) {
        processUdpRx(now_ms);
      }
    }
#else
    const bool wifi_allowed = false;
    const bool wifi_connected = false;
#endif

    syncEspNowPeer();

    const uint8_t wifi_ch = getActiveWifiChannel();
    SharedNetworkStatus net_st;
    net_st.wifi_channel = wifi_ch;
    net_st.espnow_ready = g_espnow_ready;
    net_st.wifi_connected = wifi_allowed && wifi_connected;
    net_st.wifi_rssi = (wifi_allowed && wifi_connected) ? static_cast<int8_t>(WiFi.RSSI()) : -127;
    net_st.local_ip_u32 = (wifi_allowed && wifi_connected) ? static_cast<uint32_t>(WiFi.localIP()) : 0u;
    net_st.udp_rx_packets = g_udp_rx_packets + g_serial_rx_packets;
    net_st.espnow_rx_packets = g_espnow_rx_packets;
    RoverState::publishNetworkStatus(net_st);

    if (!g_ota_in_progress) {
      if (g_serial_pc_active) {
        if ((now_ms - last_serial_telem_ms) >= 50u) {
          last_serial_telem_ms = now_ms;
          sendSerialPcTelemetry(m, wifi_ch, now_ms);
        }
        if ((now_ms - last_serial_aux_ms) >= 100u) {
          last_serial_aux_ms = now_ms;
          sendSerialPcAuxSensors(m);
        }
      }
#if ROVER_ENABLE_WIFI
      const bool high_speed_mode = (m.active_mode == MODE_HIGH_SPEED_SCURVE) ||
                                   (m.active_mode == MODE_SEMI_AUTO_ASSIST);
      const uint32_t pc_interval_ms = high_speed_mode
                                          ? RoverConfig::TELEM_INTERVAL_HIGHSPEED_MS
                                          : RoverConfig::TELEM_INTERVAL_NORMAL_MS;

      if (wifi_allowed && wifi_connected && g_services_started) {
        const bool pc_link_fresh = g_has_pc_ip && ((now_ms - g_last_udp_rx_ms) <= 4500u);
        const IPAddress bcast_ip = (~WiFi.subnetMask()) | WiFi.localIP();
        if (pc_link_fresh) {
          if ((now_ms - last_pc_telem_ms) >= pc_interval_ms) {
            last_pc_telem_ms = now_ms;
            sendPcTelemetry(m, wifi_ch, now_ms, g_pc_ip);
          }
          if ((now_ms - last_pc_aux_ms) >= 100u) {
            last_pc_aux_ms = now_ms;
            sendPcAuxSensors(m, g_pc_ip);
          }
        } else {
          if ((now_ms - last_bcast_telem_ms) >= 120u) {
            last_bcast_telem_ms = now_ms;
            sendPcTelemetry(m, wifi_ch, now_ms, bcast_ip);
          }
          if ((now_ms - last_global_bcast_ms) >= 600u) {
            last_global_bcast_ms = now_ms;
            sendPcTelemetry(m, wifi_ch, now_ms, IPAddress(255, 255, 255, 255));
          }
          if ((now_ms - last_bcast_aux_ms) >= 250u) {
            last_bcast_aux_ms = now_ms;
            sendPcAuxSensors(m, bcast_ip);
          }
        }
      }
#endif

      if (g_espnow_ready) {
        const bool imm = g_force_immediate_s3_reply;
        if (imm) {
          g_force_immediate_s3_reply = false;
        }
        const bool due_bcast = (now_ms - last_s3_bcast_ms) >= 300u;
        const bool has_peer = RoverState::isMacNonZero(g_registered_peer_mac);
        const bool telem_due = imm ||
                               (has_peer && (now_ms - last_s3_telem_ms) >= RoverConfig::ESPNOW_TELEM_INTERVAL_MS) ||
                               due_bcast;
        const uint32_t grid_interval = has_peer ? 80u : 400u;
        const bool uploading_tof = TofManager::isUploading();
        const uint32_t espnow_slot_ms = uploading_tof ? 100u : 12u;
        const bool slot_ready = (now_ms - last_espnow_any_tx_ms) >= espnow_slot_ms;
        const bool rf_slot_free = (!uploading_tof && imm) || slot_ready;

        if (telem_due && rf_slot_free) {
          last_s3_telem_ms = now_ms;
          last_espnow_any_tx_ms = now_ms;
          if (due_bcast) last_s3_bcast_ms = now_ms;
          sendS3Telemetry(m, wifi_ch, imm || due_bcast);
        } else if ((now_ms - last_s3_grid_ms) >= grid_interval && (now_ms - last_espnow_any_tx_ms) >= espnow_slot_ms) {
          last_s3_grid_ms = now_ms;
          last_espnow_any_tx_ms = now_ms;
          sendS3TofGrid(m, !has_peer);
        } else if ((now_ms - last_s3_aux_ms) >= 100u && (now_ms - last_espnow_any_tx_ms) >= espnow_slot_ms) {
          last_s3_aux_ms = now_ms;
          last_espnow_any_tx_ms = now_ms;
          sendS3AuxSensors(m, !has_peer);
        }
      }
    }

    vTaskDelay(pdMS_TO_TICKS(4));
  }
}

}  // namespace

namespace NetworkTask {

void startTask() {
  xTaskCreatePinnedToCore(core0TaskEntry, "net_core0", 12288, nullptr, 3, nullptr, 0);
}

}  // namespace NetworkTask
