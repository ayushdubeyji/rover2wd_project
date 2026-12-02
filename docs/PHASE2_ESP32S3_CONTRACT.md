# Phase 2 Integration Contract — Waveshare ESP32-S3 Remote ↔ 2WD LOLIN32 Lite Rover

> **Status:** Frozen by `carbon` (Phase 1 -> Phase 2 Handoff)
> **Canonical Binary Header:** [`contracts/protocol.h`](../contracts/protocol.h)
> **Rover MCU:** Wemos LOLIN32 Lite (ESP32, Dual-Core, ESP-NOW hook already live on Core 0)
> **Controller MCU:** Waveshare ESP32-S3-Touch-LCD-2 (`ESP32-S3R8`, 8 MB OPI PSRAM, 16 MB Flash, 240×240 ST7789 `SPI_MODE3`)

---

## 1. Binary ESP-NOW Frame Contract (Little-Endian, `#pragma pack(push, 1)`)

Both peers MUST include [`contracts/protocol.h`](../contracts/protocol.h) directly and validate `rover2wd_crc16(buf, sizeof(Pkt) - 2)` (CRC16-CCITT, polynomial `0x1021`, init `0xFFFF`, no reflection, no final XOR) before acting on any frame.

### 1.1 Uplink: `S3ToRoverCmd` (`20` bytes, S3 Controller → Rover, `50 Hz`)

| Offset | Type | Field | Range / Value | Description |
|---:|---|---|---|---|
| `0` | `uint8_t` | `magic` | `0xA7` | `ROVER2WD_ESPNOW_MAGIC` |
| `1` | `uint8_t` | `pkt_type` | `0xE1` | `PKT_ESPNOW_S3_CMD` |
| `2` | `uint16_t` | `seq` | `0..65535` | Rolling sequence counter |
| `4` | `uint8_t` | `mode` | `0..4, 255` | `0=MANUAL`, `1=HIGH_SPEED_SCURVE`, `2=SEMI_AUTO_ASSIST`, `3=ROS2_NAV`, `255=ESTOP` |
| `5` | `uint8_t` | `flags` | Bitmask | `0x01=ESTOP`, `0x02=DEADMAN_HELD`, `0x04=AIR_GESTURE`, `0x08=360_SCAN`, `0x10=RETURN_HOME`, `0x20=USE_MAG` |
| `6` | `int16_t` | `throttle_permille` | `-1000..+1000` | Forward/reverse command from `IO4` (`ADC1_CH3` VRy, 3.3V rail) |
| `8` | `int16_t` | `steer_permille` | `-1000..+1000` | Turn command / S-curve bias from `IO2` (`ADC1_CH1` VRx, 3.3V rail) |
| `10` | `uint8_t` | `max_pwm_pct` | `0` or `10..100` | `0` = keep rover setting; `10..100` = rotary encoder (`IO16/IO17`) cap override |
| `11` | `uint8_t` | `wifi_channel_hint` | `0` or `1..14` | `0` = auto; `1..14` = locked RF channel |
| `12` | `int16_t` | `air_pitch_cdeg` | `-9000..+9000` | QMI8658C (`SDA=48, SCL=47`, `0x6B`) pitch in centi-degrees |
| `14` | `int16_t` | `air_roll_cdeg` | `-9000..+9000` | QMI8658C roll in centi-degrees |
| `16` | `uint16_t` | `reserved` | `0` | Reserved for Phase 2 expansion |
| `18` | `uint16_t` | `crc16` | `0x0000..0xFFFF` | `rover2wd_crc16((const uint8_t*)&pkt, 18)` |

### 1.2 Downlink: `RoverToS3Telemetry` (`32` bytes, Rover → S3 Controller, `20 Hz`)

| Offset | Type | Field | Units | Description |
|---:|---|---|---|---|
| `0` | `uint8_t` | `magic` | `0xA7` | `ROVER2WD_ESPNOW_MAGIC` |
| `1` | `uint8_t` | `pkt_type` | `0xE2` | `PKT_ESPNOW_ROVER_TELEM` |
| `2` | `uint16_t` | `seq` | count | Rolling sequence counter |
| `4` | `int32_t` | `x_mm` | `mm` | Fused rover X coordinate in millimeters |
| `8` | `int32_t` | `y_mm` | `mm` | Fused rover Y coordinate in millimeters |
| `12` | `int16_t` | `yaw_cdeg` | `0.01 deg` | Heading yaw in centi-degrees (`-18000..+18000`) |
| `14` | `uint8_t` | `mode` | `RoverMode` | Active driving mode on rover |
| `15` | `uint8_t` | `wifi_channel` | `1..14` | Active rover Wi-Fi / ESP-NOW primary RF channel |
| `16` | `uint8_t` | `status_flags` | `STATUS_*` | `TOF_OK(b0)`, `IMU_OK(b1)`, `MAG_OK(b2)`, `USE_MAG(b3)`, `ESPNOW_READY(b4)`, `ENC_DUAL(b5)`, `ESTOP(b6)`, `SPIN360(b7)` |
| `17` | `uint8_t` | `battery_pct` | `0..100 %` | Estimated 2S Li-ion state of charge |
| `18` | `uint16_t` | `battery_mv` | `mV` | 2S rail millivolts (`6600..8400 mV`) |
| `20` | `int16_t` | `linear_vel_mms` | `mm/s` | Signed forward velocity |
| `22` | `int16_t` | `angular_vel_dps10` | `0.1 deg/s` | Signed yaw rate |
| `24` | `uint16_t` | `min_front_mm` | `mm` | Closest center-corridor VL53L5CX obstacle (`<= 4000`) |
| `26` | `uint16_t` | `left_clear_mm` | `mm` | Mean left-zone clearance (`<= 4000`) |
| `28` | `uint16_t` | `right_clear_mm` | `mm` | Mean right-zone clearance (`<= 4000`) |
| `30` | `uint16_t` | `crc16` | CRC16 | `rover2wd_crc16((const uint8_t*)&pkt, 30)` |

---

## 2. Wi-Fi Channel Coexistence & Auto-Lock Handoff

Because the LOLIN32 Lite rover operates simultaneously in `WIFI_STA` (connected to the home AP for ROS 2 UDP + dashboard OTA) and `ESP-NOW`, its radio is locked to the AP's primary 2.4 GHz channel (`WiFi.channel()`, exposed live in `RoverToS3Telemetry.wifi_channel` and on the web dashboard).

1. **Rover Boot Behavior (Already Implemented in Phase 1 `network_task.cpp`):**
   - Initializes `WiFi.mode(WIFI_STA)` and `esp_now_init()`.
   - If Wi-Fi connects to the router on channel `C`, ESP-NOW automatically operates on channel `C`. If no Wi-Fi AP is reachable (outdoor field run), rover defaults to channel `1`.
   - Auto-learns the S3 controller's MAC address on the first valid `S3ToRoverCmd` packet (or uses preconfigured `s3_peer_mac` from `PcToRoverTuning`) and begins `20 Hz` `RoverToS3Telemetry` unicast downlink immediately.
2. **S3 Controller Channel Discovery State Machine (Phase 2 S3 Firmware):**
   - Put S3 in `WIFI_STA` + `esp_wifi_set_promiscuous(true)` briefly ONLY during channel change: `esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE)`.
   - On boot or after `1000 ms` of downlink silence, sweep `ch = 1..13` (`60 ms` dwell per channel), broadcasting a zero-throttle `S3ToRoverCmd` probe (`mode = MODE_MANUAL`, `throttle_permille = 0`, `steer_permille = 0`).
   - As soon as a valid `RoverToS3Telemetry` arrives, lock onto `telem.wifi_channel` and register the rover's source MAC as peer on `channel = 0` (current channel).

---

## 3. Semi-Auto `"Eyes-Closed"` Mode (`MODE_SEMI_AUTO_ASSIST = 2`) Packet Format

In `"Eyes-Closed"` mode, the human operator commands **desired forward speed** (and optional gentle lane bias) without needing line-of-sight, while Core 1 on the LOLIN32 Lite runs `4×4 @ 60 Hz` VL53L5CX S-curve swerving autonomously:

- **S3 Control Mapping (Header P1):**
  - **Dead-Man Trigger (`IO7`, active-LOW):** Must be held (`flags |= S3_FLAG_DEADMAN_HELD`) for non-zero motion; releasing `IO7` sends `throttle_permille = 0` immediately.
  - **E-Stop Button (`IO8`, active-LOW):** Latches `mode = MODE_ESTOP` and `flags |= S3_FLAG_ESTOP`.
  - **Forward Throttle (`IO4`, `ADC1_CH3`):** Map calibrated deadzone (`±45` ADC counts around center) to `throttle_permille` in `[0 .. +1000]` (or `[-400 .. +1000]` for manual backing). **Never move joystick axes to ADC2 (`GPIO 11–18`), which corrupts readings during ESP-NOW TX.**
  - **Optional Lane Bias (`IO2`, `ADC1_CH1`):** Map to `steer_permille` in `[-1000 .. +1000]`. At `0`, the rover steers 100% autonomously via `steer = Kp * (leftClear - rightClear)`.
  - **Air-Gesture Option (`IO6` Joystick Press toggle):** Set `flags |= S3_FLAG_AIR_GESTURE` and populate `air_pitch_cdeg` / `air_roll_cdeg` from QMI8658C (`Wire.begin(48, 47, 400000)`).
- **Haptic Obstacle Feedback (`IO21`, 12 kHz LEDC PWM):**
  - `min_front_mm > 650 mm`: Haptic duty `0%`.
  - `250 mm <= min_front_mm <= 650 mm`: Proportional pulse duty `25% -> 75%`.
  - `min_front_mm < 250 mm` (emergency brake/reverse active): `100%` double-pulse alert.

---

## 4. Rendering `(x_mm, y_mm, yaw_cdeg)` on the Waveshare S3 240×240 ST7789 LCD

### 4.1 Display Driver Constraints (Non-Negotiable)
- **7-Pin CS-less ST7789 Header P2:** `DC=IO13`, `MOSI=IO11`, `SCLK=IO12`, `RST=IO14`, `BL=IO9` (`CS = GFX_NOT_DEFINED`).
- **SPI Mode:** Must use `Arduino_GFX` `Arduino_HWSPI` in **`SPI_MODE3`** (`SPI_MODE0` causes a black screen with backlight only).
- **PSRAM:** Enable `OPI PSRAM` (`8 MB Octal`) so a full `240×240×2` (`115.2 KB`) RGB565 off-screen canvas (`Arduino_Canvas`) renders tear-free at `20–30 FPS`.

### 4.2 Mini-Map & Orientation Arrow Projection (`240×240` Canvas)
Reserve a `168×168 px` viewport centered at `(cx = 120, cy = 116)` with top status bar (`0..24 px`: Mode, `wifi_channel`,rover/S3 battery) and bottom radar/speed bar (`204..239 px`):

1. **Breadcrumb Ring Buffer:** Store last `128` poses `(x_mm, y_mm)` in PSRAM when distance from previous sample `>= 30 mm`.
2. **Dynamic Scale `s` (`px / mm`):**
   - Compute bounding radius $R_{\text{mm}} = \max(1500, \max_i \sqrt{x_i^2 + y_i^2} + 300)$.
   - Scale $s = 76.0 / R_{\text{mm}}$ (`px/mm`), mapping world `(x_mm, y_mm)` (ROS FLU: `+X` forward/up on screen, `+Y` left on screen) to screen pixel:
     $$u = \text{cx} - \text{round}(y_{\text{mm}} \cdot s), \qquad v = \text{cy} - \text{round}(x_{\text{mm}} \cdot s)$$
3. **Rotating Heading Arrow (`yaw_cdeg`):**
   - Convert $\psi = \text{yaw\_cdeg} \times \frac{\pi}{18000}$.
   - Screen-space forward unit vector: $(d_u, d_v) = (-\sin\psi, -\cos\psi)$; right normal: $(n_u, n_v) = (-d_v, d_u)$.
   - Draw filled rover triangle with nose `(u + 9*du, v + 9*dv)`, rear-left `(u - 6*du - 5*nv, ...)`, rear-right `(u - 6*du + 5*nv, ...)`.
4. **3-Sector Forward Clearance Arc:**
   - Render three color-coded range wedges ahead of the nose using `left_clear_mm`, `min_front_mm`, and `right_clear_mm` (`< 250 mm` red `#FF3B30`, `250–600 mm` amber `#FF9F0A`, `> 600 mm` emerald `#30D158`).
