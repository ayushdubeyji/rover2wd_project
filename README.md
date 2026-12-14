# Rover2WD — Autonomous 2WD ToF & ROS 2 Rover

[![MCU](https://img.shields.io/badge/MCU-ESP32_LOLIN32_Lite-E7352C?style=flat-square&logo=espressif&logoColor=white)](https://platformio.org/)
[![Firmware](https://img.shields.io/badge/Firmware-FreeRTOS_%2F_Arduino-00979D?style=flat-square&logo=arduino&logoColor=white)](firmware/platformio.ini)
[![Backend](https://img.shields.io/badge/Dashboard-FastAPI_%2B_Three.js-009688?style=flat-square&logo=fastapi&logoColor=white)](dashboard/server.py)
[![ROS 2](https://img.shields.io/badge/ROS_2-EKF_%2B_slam__toolbox_%2B_Nav2-22314E?style=flat-square&logo=ros&logoColor=white)](ros2_ws/src/rover2wd_bringup/launch/rover_full.launch.py)
[![Protocol](https://img.shields.io/badge/Protocol-UDP_%2B_ESP--NOW_CRC16-4B5563?style=flat-square)](contracts/protocol.h)

Differential-drive 2WD autonomous rover built on a WEMOS LOLIN32 Lite (ESP32), pairing an 8×8 VL53L5CX Time-of-Flight matrix, dual HC-SR04 ultrasonic guards, optical wheel encoders, and an auto-probed 6/9-DOF IMU with a FastAPI/Three.js 3D digital twin dashboard and a full ROS 2 Nav2 stack.

## Demo

<!-- TODO: Add demo.gif or hardware photo here -->

## System Architecture

```mermaid
flowchart LR
    subgraph Rover["WEMOS LOLIN32 Lite (ESP32)"]
        C1["Core 1: rt_core1 & tof_bg\nVL53L5CX (0x29) + IMU/Mag + Encoders\nHC-SR04 + DRV8833 20kHz PWM"]
        C0["Core 0: net_core0\nWi-Fi STA + UDP + ESP-NOW + HTTP OTA"]
        C1 <--> C0
    end

    subgraph S3["Waveshare ESP32-S3 Remote (Phase 2)"]
        REM["Joystick + QMI8658C + ST7789 HUD"]
    end

    subgraph Host["PC / Ubuntu ROS 2 Host"]
        DASH["FastAPI + Three.js Twin (:8080)\nWebSocket /ws + 3D Surfel Export"]
        ROS["ROS 2 Bridge & Bringup\nEKF + slam_toolbox + Nav2"]
    end

    C0 <-- "ESP-NOW 0xE1..0xE4\n50Hz / 20Hz" --> REM
    C0 <-- "UDP 14550/14551\n25Hz Binary + CRC16" --> DASH
    C0 <-- "UDP or USB Serial 115200" --> ROS
```

- **Dual-Core Task Isolation:** Core 1 runs `rt_core1` (priority 5, 16 KB stack) for deterministic motor control, Madgwick AHRS (`beta = 0.08`), and obstacle avoidance, plus `tof_bg` (priority 2) for VL53L5CX ranging; Core 0 runs `net_core0` (priority 3) so Wi-Fi/ESP-NOW/OTA jitter never stalls motor PWM or safety stops.
- **Single-Source Binary Contracts:** [`contracts/protocol.h`](contracts/protocol.h) defines `#pragma pack(push, 1)` structs (`PcToRoverCmd` 24 B, `PcToRoverTuning` 32 B, `RoverToPcTelemetry` 222 B, `S3ToRoverCmd` 20 B, `RoverToS3Telemetry` 32 B, `RoverToS3TofGrid` 82 B, `RoverToAuxSensors` 16 B) protected by CRC16-CCITT (`0x1021`) and compile-time `static_assert` checks.
- **Multi-Transport Failover & Coexistence:** The rover simultaneously runs Wi-Fi STA (`rover2wd.local`) for UDP telemetry/HTTP OTA and ESP-NOW on the AP's RF channel (defaulting to channel 1 outdoors), with automatic USB serial fallback (`115200` baud) when Wi-Fi is unavailable.
- **ROS 2 & Standalone Digital Twin Parity:** [`dashboard/server.py`](dashboard/server.py) runs standalone (live UDP, USB serial, or built-in `MockRoverSim` physics) or bridges directly into ROS 2 (`robot_localization` EKF, `slam_toolbox`, `nav2_bringup`, and a `200×200` log-odds `fallback_mapper_node` for featureless hallways).

## Hardware & Tech Stack

| Component | Role | Interface / Notes |
|---|---|---|
| **WEMOS LOLIN32 Lite** | Main rover MCU (ESP32, 4 MB flash) | Dual-core FreeRTOS; onboard active-LOW LED on `GPIO 22` (`GPIO 21` absent) |
| **VL53L5CX** | Primary 3D/2D obstacle & SLAM ranging | I2C `0x29` (`SDA=19`, `SCL=23`, `LPn=18`), 4×4 @ 60 Hz or 8×8 @ 15 Hz, 84 KB ULD |
| **IMU (Auto-Probed)** | 6-DOF / 9-DOF AHRS orientation | I2C `0x68`/`0x69` (MPU6050/6500/9250/ICM20948), `0x28` (BNO055), `0x4A` (BNO085) |
| **Magnetometer (Auto-Probed)** | Toggleable yaw heading reference | I2C `0x0D` (QMC5883L), `0x1E` (HMC5883L), `0x30` (MMC5603), `0x0C` (AK8963/AK09916) |
| **Dual HC-SR04** | Front & rear close-range blind-spot guard | Front `TRIG=4, ECHO=34`; Rear `TRIG=5, ECHO=35` |
| **DRV8833 + 2× 6V BO Motors** | Differential drive (`65 mm` wheels, `136 mm` track) | `20 kHz` 10-bit PWM (`IN1=25, IN2=26, IN3=27, IN4=14`), 2S Li-ion (`~7.8 V`) |
| **Dual LM393 Encoders** | Wheel odometry & stall detection | `DO=32` (L), `DO=33` (R), 20 slots/rev, `2200 µs` ISR debounce |
| **Waveshare ESP32-S3-Touch-LCD-2** | Phase 2 handheld remote (external repo) | ESP-NOW (`0xE1..0xE4`), joystick + QMI8658C air-gesture + ST7789 HUD |

- **Firmware:** PlatformIO (`pioarduino/platform-espressif32`), Arduino-ESP32, FreeRTOS, SparkFun VL53L5CX ULD, `ArduinoOTA`, `WebServer`
- **Dashboard & Backend:** Python 3, FastAPI, Uvicorn, WebSockets, NumPy, Three.js (`GLTFLoader`, `OrbitControls`), `psutil` (lazy-imported)
- **ROS 2 Stack:** `rclpy`, `robot_state_publisher`, `robot_localization` (EKF), `slam_toolbox` (online async), `nav2_bringup`, `xacro`

## Key Features

- **Eight Arbitrated Operating Modes:** Supports `MODE_MANUAL`, `MODE_HIGH_SPEED_SCURVE` (autonomous 4×4 @ 60 Hz corridor swerving with reverse/pivot escape), `MODE_SEMI_AUTO_ASSIST` ("Eyes-Closed" human throttle + autonomous steering), `MODE_ROS2_NAV`, `MODE_BENCH_TEST`, `MODE_TABLE` (cliff/edge avoidance), `MODE_AUTO_MAP`, `MODE_ANIMAL`, and latched `MODE_ESTOP`.
- **Browser 3D Digital Twin & 3D Mesh Export:** Three.js twin (`dashboard/static/rover2wd_twin.js`) visualizes live pose, 8×8 ToF frustum rays, ultrasonic guards, IMU orientation, and surfel room mapping with `.glb` export via `/api/export_3d` (plus fleet config view).
- **Frustum Ground/Ceiling Rejection & Fallback Mapper:** `TofFrustumProjector` projects the 45°×45° VL53L5CX frustum mounted at `z = 155 mm` into `/scan` (`LaserScan`) and `/tof/points` (`PointCloud2`), feeding `slam_toolbox` or the `8.0 m × 8.0 m` (`0.04 m/cell`) Bresenham log-odds `fallback_mapper_node`.
- **Runtime Tuning & Dual OTA:** Live UDP tuning (`PcToRoverTuning`) adjusts `max_pwm_pct`, left/right motor trim, `scurve_kp`, `tof_pitch_deg`, `wheel_separation_m`, `encoder_slots`, `emergency_stop_mm`, magnetometer usage, and 1 MHz I2C; firmware updates work over `ArduinoOTA` or `POST /update` (proxied by dashboard `/api/ota`).
- **Power-Rail & Brownout Hardening:** Early C++ constructor (`earlyHoldMotorsLow`) pulls all DRV8833 pins LOW before `setup()`, `RTC_NOINIT_ATTR` tracks brownout streaks (`ESP_RST_BROWNOUT`), and soft-start/deceleration ramps + reverse deadtime (`160 ms`) protect the 2S BMS from inrush trips.

## Project Structure

```text
rover2wd_project/
├── contracts/                   # Frozen cross-language specs
│   ├── config.yaml              # Kinematics, pins, control, network defaults
│   ├── protocol.h               # Packed UDP & ESP-NOW binary structs + CRC16
│   └── ros_topics.yaml          # Canonical TF tree, topics, services, actions
├── docs/
│   └── PHASE2_ESP32S3_CONTRACT.md
├── firmware/                    # PlatformIO ESP32 project (lolin32_lite)
│   ├── include/                 # Pinout, AHRS, ToF projection, arbitration, Wi-Fi template
│   ├── lib/SparkFun_VL53L5CX/   # Vendored VL53L5CX ULD driver
│   ├── src/                     # FreeRTOS Core 0/1 tasks, motor/sensor drivers
│   ├── test/                    # C++ logic & Python unit tests
│   ├── flash.ps1 / flash.sh     # USB & HTTP OTA flash scripts
│   └── platformio.ini
├── dashboard/                   # FastAPI + Three.js digital twin server
│   ├── static/                  # Three.js twin, fleet UI, GLB models
│   ├── assets/                  # App icons
│   ├── server.py                # UDP/Serial/ROS2/Sim backend + WS + REST API
│   └── test_dashboard_e2e.py
├── ros2_ws/                     # ROS 2 packages & tests
│   ├── src/rover2wd_bridge/     # UDP/Serial bridge, simulator, ToF 3D, fallback mapper
│   ├── src/rover2wd_bringup/    # URDF/Xacro, EKF, slam_toolbox, Nav2, launch
│   └── tests/test_ros2_stack.py
└── scripts/                     # Station launchers (PS1/BAT/SH), S3 flasher, desktop entry
```

## Getting Started

### Prerequisites

- **Firmware:** PlatformIO Core (`pio`)
- **Dashboard:** Python 3.10+ with `fastapi`, `uvicorn`, `numpy`, `pyserial` (optional: `websockets`, `psutil`)
- **ROS 2 (Optional, Ubuntu):** ROS 2 with `robot_state_publisher`, `robot_localization`, `slam_toolbox`, `nav2_bringup`, `xacro`

### 1. Clone & Configure Wi-Fi

```bash
git clone https://github.com/ayushdubeyji/rover2wd_project.git
cd rover2wd_project
cp firmware/include/wifi_config.h.example firmware/include/wifi_config.h
```

Edit `firmware/include/wifi_config.h` with your local `ROVER_WIFI_SSID`, `ROVER_WIFI_PASSWORD`, `ROVER_MDNS_HOSTNAME` (default `"rover2wd"`), and optional `ROVER_DEFAULT_S3_MAC` (never commit `wifi_config.h`).

### 2. Flash Firmware

> [!CAUTION]
> Switch the 2S Li-ion battery **OFF** before connecting USB to the WEMOS LOLIN32 Lite.

```powershell
# Windows (USB or HTTP OTA to rover2wd.local)
.\firmware\flash.ps1 --usb
.\firmware\flash.ps1 --ota rover2wd.local
```

```bash
# Linux / macOS
./firmware/flash.sh --usb
./firmware/flash.sh --ota rover2wd.local
```

### 3. Run Dashboard (Live, Sim, or USB Serial)

Environment variables supported by [`dashboard/server.py`](dashboard/server.py) (no `.env.example` in repo):

- `ROVER2WD_SIM`: set to `1` to run the built-in 2D/3D room simulator without hardware
- `ROVER2WD_SERIAL`: serial port path (e.g., `COM5` or `/dev/ttyUSB0`) for wired telemetry
- `ROS_DISTRO`: automatically detected when launched inside a sourced ROS 2 environment

```powershell
# Windows launcher (opens http://localhost:8080)
.\scripts\launch_rover_station.ps1 --sim
.\scripts\launch_rover_station.ps1 --live -RoverIp rover2wd.local

# Direct FastAPI launch
python dashboard/server.py --host 0.0.0.0 --port 8080 --sim
```

### 4. Run ROS 2 Stack (Ubuntu)

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch rover2wd_bringup rover_full.launch.py sim:=true
```

## Pinout / API / Configuration Reference

### ESP32 Pinout ([`firmware/include/rover_pins_config.h`](firmware/include/rover_pins_config.h))

| Subsystem | Signal | GPIO | Notes |
|---|---|---|---|
| **Status** | Onboard LED | `22` | Active-LOW (`GPIO 21` unavailable on LOLIN32 Lite) |
| **I2C Bus** | `SDA` / `SCL` | `19` / `23` | `200 kHz` default, `1 MHz` fast mode |
| **VL53L5CX ToF** | `LPn` | `18` | I2C `0x29`, 45°×45° FOV, `z = 155 mm` |
| **Front HC-SR04** | `TRIG` / `ECHO` | `4` / `34` | Stop `200 mm`, hard stop `105 mm` |
| **Rear HC-SR04** | `TRIG` / `ECHO` | `5` / `35` | Stop `180 mm`, hard stop `105 mm` |
| **DRV8833 Left** | `IN1` / `IN2` | `25` / `26` | Alt `IN2 = 13`; `20 kHz` 10-bit PWM |
| **DRV8833 Right** | `IN3` / `IN4` | `27` / `14` | Alt `IN4 = 16`; `20 kHz` 10-bit PWM |
| **LM393 Encoders** | Left / Right `DO` | `32` / `33` | 20 slots/rev, `2200 µs` debounce |

### Network, HTTP & WebSocket Endpoints

| Interface | Endpoint / Port | Purpose |
|---|---|---|
| **Rover UDP** | `14550` / `14551` | Inbound `PcToRoverCmd` (24 B) & `PcToRoverTuning` (32 B); outbound `RoverToPcTelemetry` (222 B) |
| **Rover HTTP (`:80`)** | `GET /status`, `GET /telemetry.bin`, `POST /cmd`, `POST /update` | Device status JSON, binary snapshot, command injection, HTTP OTA binary upload |
| **Dashboard (`:8080`)** | `WS /ws`, `GET /api/health`, `GET /api/serial_ports`, `GET /api/s3_map`, `GET /api/export_3d`, `POST /api/ota`, `POST /api/serial/release`, `GET /api/fleet/config` | Real-time twin stream, serial/OTA/fleet management, `.glb` mesh export |
| **LAN Discovery** | UDP `14552` | Broadcast discovery responder for dashboard clients |

## Challenges Solved & Lessons Learned

- **LOLIN32 Lite I2C Pin Trap:** `GPIO 21` is not broken out on the WEMOS LOLIN32 Lite and `GPIO 22` is tied to the active-LOW onboard LED; relocating I2C to `SDA=19` / `SCL=23` avoided bus lockups and LED interference.
- **2S Li-ion Brownout & Boot Motor Twitch:** Initializing DRV8833 pins in an `__attribute__((constructor(101)))` hook before `setup()`, staggering motor launch (`45 ms`), and tracking `ESP_RST_BROWNOUT` streaks in `RTC_NOINIT_ATTR` eliminated startup wheel jerks and BMS trip loops.
- **BO Motor Brush Noise on Optical Encoders:** Unfiltered LM393 interrupts picked up high-frequency brush transients; enforcing a `2200 µs` pulse debounce in the ISR stabilized velocity and odometry integration.

## Current Status / Roadmap

- **Implemented:** Core 0/1 ESP32 firmware, VL53L5CX + IMU/Mag + HC-SR04 + encoder fusion, FastAPI/Three.js 3D twin dashboard, and ROS 2 `rover2wd_bridge` / `rover2wd_bringup` packages.
- **In Progress / External:** Phase 2 Waveshare ESP32-S3 handheld remote firmware lives outside this repository and integrates against [`docs/PHASE2_ESP32S3_CONTRACT.md`](docs/PHASE2_ESP32S3_CONTRACT.md). No `requirements.txt` or `.env.example` is currently committed.

## Author

- Website: [ayushdubey.tech](https://ayushdubey.tech)
- GitHub: [@ayushdubeyji](https://github.com/ayushdubeyji)
