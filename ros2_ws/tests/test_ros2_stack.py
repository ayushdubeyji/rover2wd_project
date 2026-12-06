from __future__ import annotations

import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import time
import unittest
import xml.etree.ElementTree as ET
import yaml

ROS2_WS_ROOT = Path(__file__).resolve().parents[1]
BRIDGE_SRC = ROS2_WS_ROOT / "src" / "rover2wd_bridge"
BRINGUP_SRC = ROS2_WS_ROOT / "src" / "rover2wd_bringup"
for p in (str(BRIDGE_SRC), str(BRINGUP_SRC)):
    if p not in sys.path:
        sys.path.insert(0, p)

from rover2wd_bridge.fallback_mapper import FallbackOccupancyMapper, PoseEkfSE2
from rover2wd_bridge.mock_rover_sim import MockRoverSim
from rover2wd_bridge.protocol_codec import (
    AUX_SENS_L0X_REAR,
    AUX_SENS_US_FRONT,
    AUX_SENS_US_REAR,
    CMD_FLAG_360_SCAN_SPIN,
    CMD_FLAG_ESTOP,
    FMT_PC_TO_ROVER_CMD,
    FMT_PC_TO_ROVER_TUNING,
    FMT_ROVER_TO_AUX_SENSORS,
    FMT_ROVER_TO_PC_TELEM,
    FMT_ROVER_TO_S3_TELEM,
    FMT_S3_TO_ROVER_CMD,
    MODE_ESTOP,
    MODE_HIGH_SPEED_SCURVE,
    MODE_MANUAL,
    MODE_ROS2_NAV,
    MODE_SEMI_AUTO_ASSIST,
    PKT_ESPNOW_ROVER_AUX,
    ROVER2WD_ESPNOW_MAGIC,
    ROVER2WD_TOF_CELLS_4X4,
    ROVER2WD_TOF_CELLS_8X8,
    ROVER2WD_TOF_INVALID_MM,
    SIZE_PC_TO_ROVER_CMD,
    SIZE_PC_TO_ROVER_TUNING,
    SIZE_ROVER_TO_AUX_SENSORS,
    SIZE_ROVER_TO_PC_TELEM,
    SIZE_ROVER_TO_S3_TELEM,
    SIZE_S3_TO_ROVER_CMD,
    STATUS_360_SPIN_ACTIVE,
    STATUS_ESTOP_ACTIVE,
    STATUS_TOF_OK,
    S3_FLAG_DEADMAN_HELD,
    S3_FLAG_RETURN_HOME,
    TUNE_FLAG_I2C_1MHZ,
    TUNE_FLAG_INVERT_LEFT,
    TUNE_FLAG_USE_MAG,
    PcToRoverCmd,
    PcToRoverTuning,
    RoverToAuxSensors,
    RoverToPcTelemetry,
    RoverToS3Telemetry,
    S3ToRoverCmd,
    SerialPacketFramer,
    decode_packet,
    rover2wd_crc16,
)
from rover2wd_bridge.tof_processing import TofFrustumProjector, build_frustum_unit_rays
from rover2wd_bridge.udp_bridge_node import (
    FallbackReturnHomeController,
    pack_xyz_float32,
    telemetry_to_summary_dict,
    tuning_json_to_packet,
)


def _reference_crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def _find_free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class TestProtocolCodec(unittest.TestCase):
    def test_struct_sizes_exact(self) -> None:
        import struct

        self.assertEqual(struct.calcsize(FMT_PC_TO_ROVER_CMD), 24)
        self.assertEqual(struct.calcsize(FMT_PC_TO_ROVER_TUNING), 32)
        self.assertEqual(struct.calcsize(FMT_ROVER_TO_PC_TELEM), 222)
        self.assertEqual(struct.calcsize(FMT_S3_TO_ROVER_CMD), 20)
        self.assertEqual(struct.calcsize(FMT_ROVER_TO_S3_TELEM), 32)
        self.assertEqual(struct.calcsize(FMT_ROVER_TO_AUX_SENSORS), 16)
        self.assertEqual(SIZE_PC_TO_ROVER_CMD, 24)
        self.assertEqual(SIZE_PC_TO_ROVER_TUNING, 32)
        self.assertEqual(SIZE_ROVER_TO_PC_TELEM, 222)
        self.assertEqual(SIZE_S3_TO_ROVER_CMD, 20)
        self.assertEqual(SIZE_ROVER_TO_S3_TELEM, 32)
        self.assertEqual(SIZE_ROVER_TO_AUX_SENSORS, 16)

        default_tune = PcToRoverTuning()
        self.assertEqual(default_tune.max_pwm_pct, 85)
        self.assertEqual(default_tune.flags, TUNE_FLAG_INVERT_LEFT)
        self.assertEqual(default_tune.flags & TUNE_FLAG_USE_MAG, 0)

    def test_crc16_matches_reference_c_impl(self) -> None:
        self.assertEqual(rover2wd_crc16(b"123456789"), 0x29B1)
        sample = bytes(range(256))
        self.assertEqual(rover2wd_crc16(sample), _reference_crc16_ccitt(sample))

    def test_roundtrip_all_five_packets_and_crc_tamper(self) -> None:
        cmd = PcToRoverCmd(
            seq=42,
            mode=MODE_ROS2_NAV,
            cmd_flags=CMD_FLAG_360_SCAN_SPIN,
            linear_vel_mps=0.35,
            angular_vel_radps=-1.25,
            throttle_permille=480,
            steer_permille=-310,
        )
        raw_cmd = cmd.pack()
        self.assertEqual(len(raw_cmd), 24)
        dec_cmd = decode_packet(raw_cmd)
        self.assertIsInstance(dec_cmd, PcToRoverCmd)
        self.assertEqual(dec_cmd.seq, 42)
        self.assertEqual(dec_cmd.mode, MODE_ROS2_NAV)
        self.assertAlmostEqual(dec_cmd.linear_vel_mps, 0.35, places=5)
        self.assertAlmostEqual(dec_cmd.angular_vel_radps, -1.25, places=5)
        self.assertEqual(dec_cmd.throttle_permille, 480)
        self.assertEqual(dec_cmd.steer_permille, -310)

        tuning = PcToRoverTuning(
            max_pwm_pct=75,
            left_trim_pct=-4,
            right_trim_pct=3,
            flags=TUNE_FLAG_USE_MAG | TUNE_FLAG_I2C_1MHZ,
            scurve_kp=0.92,
            tof_pitch_deg=3.5,
            wheel_separation_m=0.136,
            encoder_slots=20,
            emergency_stop_mm=260,
            s3_peer_mac=bytes.fromhex("246F28AABBCC"),
        )
        raw_tuning = tuning.pack()
        self.assertEqual(len(raw_tuning), 32)
        dec_tuning = decode_packet(raw_tuning)
        self.assertIsInstance(dec_tuning, PcToRoverTuning)
        self.assertEqual(dec_tuning.max_pwm_pct, 75)
        self.assertEqual(dec_tuning.left_trim_pct, -4)
        self.assertEqual(dec_tuning.right_trim_pct, 3)
        self.assertAlmostEqual(dec_tuning.scurve_kp, 0.92, places=5)
        self.assertAlmostEqual(dec_tuning.tof_pitch_deg, 3.5, places=5)
        self.assertEqual(dec_tuning.s3_peer_mac, bytes.fromhex("246F28AABBCC"))

        tof_vals = [500 + i * 25 for i in range(64)]
        telem = RoverToPcTelemetry(
            seq=1099,
            timestamp_ms=88412,
            mode=MODE_HIGH_SPEED_SCURVE,
            status_flags=STATUS_TOF_OK,
            wifi_channel=6,
            tof_resolution=64,
            odom_x_m=1.25,
            odom_y_m=-0.45,
            odom_yaw_rad=0.72,
            linear_vel_mps=0.48,
            angular_vel_radps=0.31,
            enc_left_ticks=340,
            enc_right_ticks=355,
            pwm_left_permille=610,
            pwm_right_permille=640,
            quat_w=0.935,
            quat_x=0.0,
            quat_y=0.0,
            quat_z=0.354,
            gyro_z_radps=0.31,
            accel_z_mps2=9.81,
            battery_mv=7920,
            imu_i2c_addr=0x68,
            mag_i2c_addr=0x0D,
            tof_mm=tof_vals,
        )
        raw_telem = telem.pack()
        self.assertEqual(len(raw_telem), 222)
        dec_telem = decode_packet(raw_telem)
        self.assertIsInstance(dec_telem, RoverToPcTelemetry)
        self.assertEqual(dec_telem.seq, 1099)
        self.assertAlmostEqual(dec_telem.odom_x_m, 1.25, places=5)
        self.assertEqual(list(dec_telem.tof_mm), tof_vals)

        s3_cmd = S3ToRoverCmd(
            seq=77,
            mode=MODE_SEMI_AUTO_ASSIST,
            flags=S3_FLAG_DEADMAN_HELD,
            throttle_permille=620,
            steer_permille=-120,
            max_pwm_pct=70,
            wifi_channel_hint=6,
            air_pitch_cdeg=450,
            air_roll_cdeg=-220,
        )
        raw_s3_cmd = s3_cmd.pack()
        self.assertEqual(len(raw_s3_cmd), 20)
        dec_s3_cmd = decode_packet(raw_s3_cmd)
        self.assertIsInstance(dec_s3_cmd, S3ToRoverCmd)
        self.assertEqual(dec_s3_cmd.seq, 77)
        self.assertEqual(dec_s3_cmd.throttle_permille, 620)
        self.assertEqual(dec_s3_cmd.air_roll_cdeg, -220)

        s3_telem = RoverToS3Telemetry(
            seq=88,
            x_mm=1250,
            y_mm=-450,
            yaw_cdeg=4125,
            mode=MODE_SEMI_AUTO_ASSIST,
            wifi_channel=6,
            status_flags=STATUS_TOF_OK,
            battery_pct=88,
            battery_mv=7920,
            linear_vel_mms=480,
            angular_vel_dps10=178,
            min_front_mm=820,
            left_clear_mm=1450,
            right_clear_mm=1120,
        )
        raw_s3_telem = s3_telem.pack()
        self.assertEqual(len(raw_s3_telem), 32)
        dec_s3_telem = decode_packet(raw_s3_telem)
        self.assertIsInstance(dec_s3_telem, RoverToS3Telemetry)
        self.assertEqual(dec_s3_telem.x_mm, 1250)
        self.assertEqual(dec_s3_telem.min_front_mm, 820)

        tampered = bytearray(raw_telem)
        tampered[12] ^= 0xFF
        with self.assertRaises(ValueError):
            RoverToPcTelemetry.unpack(bytes(tampered))

    def test_bridge_pure_python_helpers(self) -> None:
        telem = RoverToPcTelemetry(seq=5, mode=MODE_MANUAL, status_flags=STATUS_TOF_OK, battery_mv=7800)
        summary = telemetry_to_summary_dict(telem)
        self.assertTrue(summary["tof_ok"])
        self.assertEqual(summary["battery_mv"], 7800)

        tuned = tuning_json_to_packet(
            json.dumps({"max_pwm_pct": 95, "tof_pitch_deg": 2.5})
        )
        self.assertEqual(tuned.max_pwm_pct, 95)
        self.assertAlmostEqual(tuned.tof_pitch_deg, 2.5, places=4)
        self.assertNotEqual(tuned.flags & TUNE_FLAG_INVERT_LEFT, 0)
        self.assertEqual(tuned.flags & TUNE_FLAG_USE_MAG, 0)

        aux_pc = RoverToAuxSensors(seq=9, rear_mm=310, sensor_mask=AUX_SENS_L0X_REAR)
        raw_aux_pc = aux_pc.pack()
        self.assertEqual(len(raw_aux_pc), 16)
        dec_aux_pc = decode_packet(raw_aux_pc)
        self.assertIsInstance(dec_aux_pc, RoverToAuxSensors)
        self.assertEqual(dec_aux_pc.rear_mm, 310)

        aux_s3 = RoverToAuxSensors(
            seq=10,
            rear_mm=220,
            sensor_mask=AUX_SENS_L0X_REAR,
            magic=ROVER2WD_ESPNOW_MAGIC,
            pkt_type=PKT_ESPNOW_ROVER_AUX,
        )
        self.assertEqual(decode_packet(aux_s3.pack()).rear_mm, 220)

        framer = SerialPacketFramer()
        stream = b"[ROVER] Boot log line\r\n\xA5BAD_NOISE" + telem.pack() + b"\r\n[BENCH] ignored\r\n" + raw_aux_pc
        parsed_pkts = []
        for i in range(0, len(stream), 17):
            parsed_pkts.extend(framer.feed(stream[i : i + 17]))
        self.assertEqual(len(parsed_pkts), 2)
        self.assertIsInstance(parsed_pkts[0], RoverToPcTelemetry)
        self.assertIsInstance(parsed_pkts[1], RoverToAuxSensors)

        blob = pack_xyz_float32([(1.0, 2.0, 3.0), (-0.5, 0.25, 0.1)])
        self.assertEqual(len(blob), 24)


class TestUrdfAndBringupConfigs(unittest.TestCase):
    def test_urdf_geometry_and_frames(self) -> None:
        urdf_path = BRINGUP_SRC / "urdf" / "rover2wd.urdf"
        xacro_path = BRINGUP_SRC / "urdf" / "rover2wd.urdf.xacro"
        self.assertTrue(urdf_path.is_file())
        self.assertTrue(xacro_path.is_file())

        root = ET.parse(urdf_path).getroot()
        self.assertEqual(root.attrib.get("name"), "rover2wd")

        links = {lnk.attrib["name"]: lnk for lnk in root.findall("link")}
        for expected_link in (
            "base_link",
            "left_wheel_link",
            "right_wheel_link",
            "caster_link",
            "tof_link",
            "imu_link",
            "front_ultrasonic_link",
            "rear_ultrasonic_link",
        ):
            self.assertIn(expected_link, links)

        joints = {jnt.attrib["name"]: jnt for jnt in root.findall("joint")}

        tof_xyz = [float(v) for v in joints["tof_joint"].find("origin").attrib["xyz"].split()]
        self.assertAlmostEqual(tof_xyz[0], 0.050, places=5)
        self.assertAlmostEqual(tof_xyz[1], 0.000, places=5)
        self.assertAlmostEqual(tof_xyz[2], 0.155, places=5)

        imu_xyz = [float(v) for v in joints["imu_joint"].find("origin").attrib["xyz"].split()]
        self.assertAlmostEqual(imu_xyz[0], 0.000, places=5)
        self.assertAlmostEqual(imu_xyz[1], 0.000, places=5)
        self.assertAlmostEqual(imu_xyz[2], 0.065, places=5)

        lw_xyz = [float(v) for v in joints["left_wheel_joint"].find("origin").attrib["xyz"].split()]
        rw_xyz = [float(v) for v in joints["right_wheel_joint"].find("origin").attrib["xyz"].split()]
        wheel_separation = lw_xyz[1] - rw_xyz[1]
        self.assertAlmostEqual(lw_xyz[1], 0.068, places=5)
        self.assertAlmostEqual(rw_xyz[1], -0.068, places=5)
        self.assertAlmostEqual(wheel_separation, 0.136, places=5)
        self.assertAlmostEqual(lw_xyz[2], 0.0325, places=5)

        lw_cyl = links["left_wheel_link"].find("visual/geometry/cylinder")
        self.assertIsNotNone(lw_cyl)
        self.assertAlmostEqual(float(lw_cyl.attrib["radius"]), 0.0325, places=5)
        self.assertAlmostEqual(float(lw_cyl.attrib["length"]), 0.0245, places=5)

        chassis_vis = links["base_link"].find("visual[@name='chassis_visual']")
        self.assertIsNotNone(chassis_vis)
        box_dims = [float(v) for v in chassis_vis.find("geometry/box").attrib["size"].split()]
        box_orig = [float(v) for v in chassis_vis.find("origin").attrib["xyz"].split()]
        self.assertAlmostEqual(box_dims[0], 0.130, places=5)
        self.assertAlmostEqual(box_dims[1], 0.104, places=5)
        self.assertAlmostEqual(box_dims[2], 0.040, places=5)
        self.assertAlmostEqual(box_orig[2] + 0.5 * box_dims[2], 0.060, places=5)

        ET.parse(xacro_path)

    def test_nav2_ekf_slam_and_launch_configs(self) -> None:
        nav2_cfg = yaml.safe_load((BRINGUP_SRC / "config" / "nav2_params.yaml").read_text(encoding="utf-8"))
        local_params = nav2_cfg["local_costmap"]["local_costmap"]["ros__parameters"]
        global_params = nav2_cfg["global_costmap"]["global_costmap"]["ros__parameters"]
        self.assertAlmostEqual(float(local_params["robot_radius"]), 0.115, places=5)
        self.assertAlmostEqual(float(global_params["robot_radius"]), 0.115, places=5)
        self.assertEqual(local_params["obstacle_layer"]["scan"]["topic"], "/scan")
        self.assertEqual(global_params["obstacle_layer"]["scan"]["topic"], "/scan")
        self.assertIn("front_us_scan", local_params["obstacle_layer"]["observation_sources"])
        self.assertIn("front_us_scan", global_params["obstacle_layer"]["observation_sources"])
        self.assertIn("rear_scan", local_params["obstacle_layer"]["observation_sources"])
        self.assertIn("rear_scan", global_params["obstacle_layer"]["observation_sources"])
        self.assertIn("spin", nav2_cfg["behavior_server"]["ros__parameters"]["behavior_plugins"])
        self.assertIn("backup", nav2_cfg["behavior_server"]["ros__parameters"]["behavior_plugins"])

        ekf_cfg = yaml.safe_load((BRINGUP_SRC / "config" / "ekf.yaml").read_text(encoding="utf-8"))
        ekf_params = ekf_cfg["ekf_filter_node"]["ros__parameters"]
        self.assertEqual(ekf_params["odom0"], "/odom/wheel")
        self.assertEqual(ekf_params["imu0"], "/imu/data")
        self.assertTrue(ekf_params["publish_tf"])
        self.assertFalse(bool(ekf_params["odom0_config"][11]))
        self.assertFalse(bool(ekf_params["imu0_config"][5] and ekf_params["imu0_config"][11]))

        slam_cfg = yaml.safe_load(
            (BRINGUP_SRC / "config" / "slam_toolbox_online_async.yaml").read_text(encoding="utf-8")
        )
        slam_params = slam_cfg["slam_toolbox"]["ros__parameters"]
        self.assertEqual(slam_params["scan_topic"], "/scan")
        self.assertAlmostEqual(float(slam_params["resolution"]), 0.04, places=4)

        launch_src = (BRINGUP_SRC / "launch" / "rover_full.launch.py").read_text(encoding="utf-8")
        compile(launch_src, "rover_full.launch.py", "exec")
        self.assertNotIn("rviz", launch_src.lower())
        self.assertNotIn("gazebo", launch_src.lower())


class TestTofProcessing(unittest.TestCase):
    def test_floor_and_ceiling_rejection_and_obstacle_scan(self) -> None:
        projector = TofFrustumProjector(tof_pitch_deg=0.0)
        rays_8, _ = build_frustum_unit_rays(8)

        grid_mm = [ROVER2WD_TOF_INVALID_MM] * 64
        for idx, (ux, uy, uz) in enumerate(rays_8):
            row = idx // 8
            col = idx % 8
            if uz < -1e-5:
                t_floor = 0.155 / (-uz)
                if t_floor < 4.0:
                    grid_mm[idx] = int(round(t_floor * 1000.0))
            if row == 0 and uz > 1e-5:
                t_ceil = (0.55 - 0.155) / uz
                if t_ceil < 4.0:
                    grid_mm[idx] = int(round(t_ceil * 1000.0))
            if row in (3, 4) and col in (3, 4):
                t_obs = 1.15 / ux
                grid_mm[idx] = int(round(t_obs * 1000.0))

        res = projector.project(grid_mm, tof_resolution=ROVER2WD_TOF_CELLS_8X8)
        self.assertGreater(res.rejected_floor_count, 0)
        self.assertGreater(res.rejected_ceiling_count, 0)
        self.assertEqual(len(res.points_base), 4)
        for _, _, zb in res.points_base:
            self.assertGreaterEqual(zb, 0.035)
            self.assertLessEqual(zb, 0.450)

        self.assertEqual(len(res.scan_ranges), 8)
        for beam_idx in (0, 1, 2, 5, 6, 7):
            self.assertTrue(math.isinf(res.scan_ranges[beam_idx]))
        for beam_idx in (3, 4):
            self.assertAlmostEqual(res.scan_ranges[beam_idx], 1.15, delta=0.04)

    def test_pitched_tof_rejects_floor_cleanly(self) -> None:
        pitch_deg = 6.0
        pitch_rad = math.radians(pitch_deg)
        cos_p, sin_p = math.cos(pitch_rad), math.sin(pitch_rad)
        rays_4, _ = build_frustum_unit_rays(4)

        grid_mm = [ROVER2WD_TOF_INVALID_MM] * 16
        for idx, (ux, uy, uz) in enumerate(rays_4):
            bz = -ux * sin_p + uz * cos_p
            if bz < -1e-5:
                t_floor = 0.155 / (-bz)
                if t_floor < 4.0:
                    grid_mm[idx] = int(round(t_floor * 1000.0))

        proj = TofFrustumProjector(tof_pitch_deg=pitch_deg)
        res = proj.project(grid_mm, tof_resolution=ROVER2WD_TOF_CELLS_4X4)
        self.assertGreater(res.rejected_floor_count, 0)
        self.assertEqual(len(res.points_base), 0)
        self.assertTrue(all(math.isinf(r) for r in res.scan_ranges))

    def test_floor_rejected_rays_do_not_erase_mapped_wall(self) -> None:
        mapper = FallbackOccupancyMapper()
        proj_wall = TofFrustumProjector(tof_pitch_deg=0.0)
        wall_grid = [1400] * 64
        wall_res = proj_wall.project(wall_grid, tof_resolution=ROVER2WD_TOF_CELLS_8X8)
        for _ in range(3):
            mapper.integrate_scan(0.0, 0.0, 0.0, wall_res.scan_ranges, wall_res.angle_min, wall_res.angle_increment)
        gx_w, gy_w = mapper.world_to_grid(1.45, 0.06)
        occ_before = mapper.get_occupancy_grid()[gy_w * mapper.width_cells + gx_w]
        _, _, occ_cnt_before = mapper.count_cell_states()
        self.assertGreaterEqual(occ_before, 65)

        steep_pitch = 22.0
        pitch_rad = math.radians(steep_pitch)
        cos_p, sin_p = math.cos(pitch_rad), math.sin(pitch_rad)
        rays_8, _ = build_frustum_unit_rays(8)
        floor_only = [ROVER2WD_TOF_INVALID_MM] * 64
        for idx, (ux, uy, uz) in enumerate(rays_8):
            bz = -ux * sin_p + uz * cos_p
            if bz < -1e-4:
                t_floor = 0.155 / (-bz)
                floor_only[idx] = max(30, min(3900, int(round(t_floor * 1000.0))))

        proj_steep = TofFrustumProjector(tof_pitch_deg=steep_pitch)
        res_steep = proj_steep.project(floor_only, tof_resolution=ROVER2WD_TOF_CELLS_8X8)
        self.assertGreater(res_steep.rejected_floor_count, 0)
        self.assertTrue(all(math.isnan(r) for r in res_steep.scan_ranges))

        for _ in range(8):
            mapper.integrate_scan(0.0, 0.0, 0.0, res_steep.scan_ranges, res_steep.angle_min, res_steep.angle_increment)
        occ_after = mapper.get_occupancy_grid()[gy_w * mapper.width_cells + gx_w]
        _, _, occ_cnt_after = mapper.count_cell_states()
        self.assertEqual(occ_after, occ_before)
        self.assertEqual(occ_cnt_after, occ_cnt_before)

    def test_pose_ekf_zeroed_odom_vs_unzeroed_quat_yaw_and_dynamic_map(self) -> None:
        ekf = PoseEkfSE2()
        for step_i in range(15):
            x_odom = step_i * 0.03
            px, py, pyaw = ekf.step(
                dt=0.04,
                wheel_linear_vel_mps=0.75 if step_i > 0 else 0.0,
                wheel_angular_vel_radps=0.0,
                imu_gyro_z_radps=0.0,
                imu_yaw_rad=1.42,
                odom_x_m=x_odom,
                odom_y_m=0.0,
            )
        self.assertLess(abs(pyaw), 0.08)
        self.assertGreater(px, 0.35)
        self.assertLess(abs(py), 0.05)

        px_z, py_z, pyaw_z = ekf.step(0.04, 0.0, 0.0, 0.0, imu_yaw_rad=1.42, odom_x_m=0.0, odom_y_m=0.0, odom_yaw_rad=0.0)
        self.assertLess(abs(pyaw_z), 0.05)
        self.assertLess(math.hypot(px_z, py_z), 0.05)

        mapper = FallbackOccupancyMapper()
        mapper.integrate_scan(0.0, 0.0, 0.0, [4.85], 0.0, 0.1, range_max_m=6.0)
        self.assertGreater(mapper.width_cells, 200)
        gx, gy = mapper.world_to_grid(4.915, 0.0)
        self.assertTrue(mapper.in_bounds(gx, gy))
        self.assertGreaterEqual(mapper.get_occupancy_grid()[gy * mapper.width_cells + gx], 65)


class TestRearToFAndStuckRecovery(unittest.TestCase):
    def test_dual_ultrasonic_maps_sectors_and_guards_front_and_rear(self) -> None:
        mapper = FallbackOccupancyMapper()
        for _ in range(3):
            mapper.integrate_ultrasonic_pair(
                0.0,
                0.0,
                0.0,
                front_us_mm=200,
                rear_mm=180,
                sensor_mask=AUX_SENS_US_FRONT | AUX_SENS_US_REAR,
            )
        gx_f, gy_f = mapper.world_to_grid(0.265, 0.0)
        gx_r, gy_r = mapper.world_to_grid(-0.245, 0.0)
        grid = mapper.get_occupancy_grid()
        self.assertGreaterEqual(grid[gy_f * mapper.width_cells + gx_f], 65)
        self.assertGreaterEqual(grid[gy_r * mapper.width_cells + gx_r], 65)
        self.assertLess(mapper.query_rear_clearance_m(0.0, 0.0, 0.0), 0.30)

        # Low obstacle seen ONLY by front 0-deg ultrasonic (ToF sees open 2.0m above it)
        proj_clear = TofFrustumProjector().project([2000] * 64, tof_resolution=ROVER2WD_TOF_CELLS_8X8)
        ctrl = FallbackReturnHomeController(2.0, 0.0, 0.0, mapper=mapper)
        ctrl.start(2.0, 0.0, 0.0)
        v_cmd, w_cmd, done = ctrl.compute_cmd(
            0.0,
            0.0,
            0.0,
            proj_clear,
            front_us_mm=180,
            rear_mm=180,
            aux_sensor_mask=AUX_SENS_US_FRONT | AUX_SENS_US_REAR,
            now_s=1.0,
        )
        self.assertFalse(done)
        self.assertGreaterEqual(v_cmd, 0.0)
        self.assertGreater(abs(w_cmd), 0.5)

    def test_rear_vl53l0x_maps_sector_and_blocks_unsafe_reverse(self) -> None:
        mapper = FallbackOccupancyMapper()
        for _ in range(3):
            mapper.integrate_rear_range(0.0, 0.0, 0.0, rear_mm=180, sensor_mask=AUX_SENS_L0X_REAR)
        gx_r, gy_r = mapper.world_to_grid(-0.245, 0.0)
        self.assertGreaterEqual(mapper.get_occupancy_grid()[gy_r * mapper.width_cells + gx_r], 65)
        self.assertLess(mapper.query_rear_clearance_m(0.0, 0.0, 0.0), 0.30)

        proj_blocked = TofFrustumProjector().project([180] * 64, tof_resolution=ROVER2WD_TOF_CELLS_8X8)
        ctrl = FallbackReturnHomeController(2.0, 0.0, 0.0, mapper=mapper)
        ctrl.start(2.0, 0.0, 0.0)
        v_cmd, w_cmd, done = ctrl.compute_cmd(
            0.0,
            0.0,
            0.0,
            proj_blocked,
            rear_mm=180,
            aux_sensor_mask=AUX_SENS_L0X_REAR,
            now_s=1.0,
        )
        self.assertFalse(done)
        self.assertGreaterEqual(v_cmd, 0.0)
        self.assertGreater(abs(w_cmd), 0.5)

    def test_stuck_recovery_360_scan_and_hysteresis_escape(self) -> None:
        mapper = FallbackOccupancyMapper()
        proj = TofFrustumProjector()
        # Paint front wall and left wall so +Y/-pi/2 or -pi/2 corridor is best open escape
        wall_front = [220] * 64
        r_f = proj.project(wall_front, tof_resolution=ROVER2WD_TOF_CELLS_8X8)
        for _ in range(3):
            mapper.integrate_scan(0.0, 0.0, 0.0, r_f.scan_ranges, r_f.angle_min, r_f.angle_increment)
            mapper.integrate_scan(0.0, 0.0, math.pi * 0.5, r_f.scan_ranges, r_f.angle_min, r_f.angle_increment)
            mapper.integrate_rear_range(0.0, 0.0, 0.0, rear_mm=1500, sensor_mask=AUX_SENS_L0X_REAR)

        ctrl = FallbackReturnHomeController(2.0, 0.0, 0.0, mapper=mapper)
        ctrl.start(2.0, 0.0, 0.0)

        # Hysteresis check: slight L/R swings inside deadband must NOT oscillate turn sign
        p_l = proj.project([900] * 32 + [850] * 32, tof_resolution=ROVER2WD_TOF_CELLS_8X8)
        p_l = type(p_l)(**{**p_l.__dict__, "min_front_mm": 190, "left_clear_mm": 820, "right_clear_mm": 780})
        p_r = type(p_l)(**{**p_l.__dict__, "min_front_mm": 190, "left_clear_mm": 780, "right_clear_mm": 820})
        _, w1, _ = ctrl.compute_cmd(0.0, 0.0, 0.0, p_l, rear_mm=1500, aux_sensor_mask=AUX_SENS_L0X_REAR, now_s=10.0)
        _, w2, _ = ctrl.compute_cmd(0.0, 0.0, 0.0, p_r, rear_mm=1500, aux_sensor_mask=AUX_SENS_L0X_REAR, now_s=10.1)
        self.assertGreater(w1 * w2, 0.0)

        # Stuck detection -> CLEAR_LOCAL -> BACK_UP -> SPIN_360 -> GAP_PLAN
        seen_states: list[str] = []
        t_s = 12.0
        yaw_s = 0.0
        for step_idx in range(90):
            t_s += 0.1
            v_c, w_c, _ = ctrl.compute_cmd(
                0.0,
                0.0,
                yaw_s,
                p_l,
                rear_mm=1500,
                aux_sensor_mask=AUX_SENS_L0X_REAR,
                now_s=t_s,
            )
            yaw_s = math.atan2(math.sin(yaw_s + w_c * 0.1), math.cos(yaw_s + w_c * 0.1))
            if not seen_states or seen_states[-1] != ctrl.recovery_state:
                seen_states.append(ctrl.recovery_state)
            if "GAP_PLAN" in seen_states:
                break
        self.assertIn("CLEAR_LOCAL", seen_states)
        self.assertIn("BACK_UP", seen_states)
        self.assertIn("SPIN_360", seen_states)
        self.assertIn("GAP_PLAN", seen_states)

    def test_caster_stuck_virtual_hazard_and_guarded_unwedge(self) -> None:
        mapper = FallbackOccupancyMapper()
        proj = TofFrustumProjector()
        # Open ToF columns at 1.6m (NOT front-blocked!) while caster is wedged and wheels slip
        open_grid = [1600] * 64
        p_open = proj.project(open_grid, tof_resolution=ROVER2WD_TOF_CELLS_8X8)
        ctrl = FallbackReturnHomeController(2.5, 0.0, 0.0, mapper=mapper)
        ctrl.start(2.5, 0.0, 0.0)

        t_s = 20.0
        for i in range(18):
            t_s += 0.05
            ax = 1.6 if (i % 2 == 0) else -1.6
            ay = 0.8 if (i % 2 == 0) else -0.8
            v_c, w_c, _ = ctrl.compute_cmd(
                0.0,
                0.0,
                0.0,
                p_open,
                rear_mm=1400,
                aux_sensor_mask=AUX_SENS_L0X_REAR,
                now_s=t_s,
                linear_vel_mps=0.14,  # slipping wheels report forward velocity!
                angular_vel_radps=0.02,
                accel_x_mps2=ax,
                accel_y_mps2=ay,
                gyro_z_radps=0.02,
            )
            if ctrl.caster_stuck_triggered:
                break

        self.assertTrue(ctrl.caster_stuck_triggered)
        gx_v, gy_v = mapper.world_to_grid(0.18, 0.0)
        self.assertGreaterEqual(mapper.get_occupancy_grid()[gy_v * mapper.width_cells + gx_v], 65)
        self.assertIn(ctrl.recovery_state, ("CLEAR_LOCAL", "BACK_UP"))

        # Verify MockRoverSim caster-stuck triggers guarded un-wedge in MODE_HIGH_SPEED_SCURVE
        sim = MockRoverSim(bind_sockets=False)
        sim.set_pose(0.0, 0.0, 0.0)
        sim.apply_packet_bytes(PcToRoverCmd(seq=1, mode=MODE_HIGH_SPEED_SCURVE).pack())
        sim.set_caster_stuck(True)
        for _ in range(45):
            sim.step(0.03)
        self.assertGreaterEqual(sim.caster_stuck_escape_count, 1)


class TestLiveSimAndFallbackMapper(unittest.TestCase):
    def setUp(self) -> None:
        self.cmd_port = _find_free_udp_port()
        self.telem_port = _find_free_udp_port()
        while self.telem_port == self.cmd_port:
            self.telem_port = _find_free_udp_port()

        self.rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx_sock.bind(("127.0.0.1", self.telem_port))
        self.rx_sock.settimeout(0.25)

        self.tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sim = MockRoverSim(
            cmd_host="127.0.0.1",
            cmd_port=self.cmd_port,
            telem_host="127.0.0.1",
            telem_port=self.telem_port,
            physics_rate_hz=120.0,
            telem_rate_hz=50.0,
            bind_sockets=True,
        )
        self.sim.start()

    def tearDown(self) -> None:
        self.sim.stop()
        self.rx_sock.close()
        self.tx_sock.close()

    def _send_packet(self, payload: bytes) -> None:
        self.tx_sock.sendto(payload, ("127.0.0.1", self.cmd_port))

    def _recv_latest_telemetry(self, timeout_s: float = 0.5) -> RoverToPcTelemetry:
        deadline = time.monotonic() + timeout_s
        latest: RoverToPcTelemetry | None = None
        while time.monotonic() < deadline:
            try:
                raw, _ = self.rx_sock.recvfrom(512)
                try:
                    pkt = decode_packet(raw)
                    if isinstance(pkt, RoverToPcTelemetry):
                        latest = pkt
                except ValueError:
                    pass
                self.rx_sock.setblocking(False)
                while True:
                    try:
                        raw2, _ = self.rx_sock.recvfrom(512)
                        try:
                            pkt2 = decode_packet(raw2)
                            if isinstance(pkt2, RoverToPcTelemetry):
                                latest = pkt2
                        except ValueError:
                            pass
                    except (BlockingIOError, OSError):
                        break
                self.rx_sock.settimeout(0.25)
                if latest is not None:
                    return latest
            except socket.timeout:
                continue
        raise AssertionError("Timed out waiting for UDP RoverToPcTelemetry from MockRoverSim")

    def test_live_udp_modes_mapping_and_return_home(self) -> None:
        projector = TofFrustumProjector()
        mapper = FallbackOccupancyMapper()
        ekf = PoseEkfSE2()

        tune = PcToRoverTuning(max_pwm_pct=75, scurve_kp=0.90, emergency_stop_mm=250)
        self._send_packet(tune.pack())

        seq = 1
        t_end = time.monotonic() + 1.1
        scurve_telem: RoverToPcTelemetry | None = None
        while time.monotonic() < t_end:
            self._send_packet(PcToRoverCmd(seq=seq, mode=MODE_HIGH_SPEED_SCURVE).pack())
            seq += 1
            scurve_telem = self._recv_latest_telemetry()
            time.sleep(0.03)

        assert scurve_telem is not None
        self.assertEqual(scurve_telem.mode, MODE_HIGH_SPEED_SCURVE)
        self.assertEqual(scurve_telem.tof_resolution, ROVER2WD_TOF_CELLS_4X4)
        self.assertGreater(scurve_telem.odom_x_m, 0.20)

        x_before_semi = scurve_telem.odom_x_m
        y_before_semi = scurve_telem.odom_y_m
        t_end = time.monotonic() + 0.9
        semi_telem = scurve_telem
        while time.monotonic() < t_end:
            self._send_packet(
                PcToRoverCmd(
                    seq=seq,
                    mode=MODE_SEMI_AUTO_ASSIST,
                    throttle_permille=700,
                    steer_permille=0,
                ).pack()
            )
            seq += 1
            semi_telem = self._recv_latest_telemetry()
            time.sleep(0.03)

        travel_semi = math.hypot(semi_telem.odom_x_m - x_before_semi, semi_telem.odom_y_m - y_before_semi)
        self.assertEqual(semi_telem.mode, MODE_SEMI_AUTO_ASSIST)
        self.assertGreater(travel_semi, 0.12)

        self.sim.set_pose(0.0, 0.0, 0.0)
        ekf.reset(0.0, 0.0, 0.0)
        self._send_packet(
            PcToRoverCmd(seq=seq, mode=MODE_MANUAL, cmd_flags=CMD_FLAG_360_SCAN_SPIN).pack()
        )
        seq += 1

        saw_spin_active = False
        spin_completed = False
        last_ts = time.monotonic()
        deadline = last_ts + 6.0
        while time.monotonic() < deadline:
            self._send_packet(PcToRoverCmd(seq=seq, mode=MODE_MANUAL, cmd_flags=0).pack())
            seq += 1
            pkt = self._recv_latest_telemetry()
            now = time.monotonic()
            dt = max(0.005, now - last_ts)
            last_ts = now

            px, py, pyaw = ekf.step(
                dt=dt,
                wheel_linear_vel_mps=pkt.linear_vel_mps,
                wheel_angular_vel_radps=pkt.angular_vel_radps,
                imu_gyro_z_radps=pkt.gyro_z_radps,
                imu_yaw_rad=pkt.odom_yaw_rad,
                odom_x_m=pkt.odom_x_m,
                odom_y_m=pkt.odom_y_m,
            )
            proj = projector.project(pkt.active_tof_cells(), tof_resolution=pkt.tof_resolution)
            mapper.integrate_scan(
                pose_x_m=px,
                pose_y_m=py,
                pose_yaw_rad=pyaw,
                ranges=proj.scan_ranges,
                angle_min_rad=proj.angle_min,
                angle_increment_rad=proj.angle_increment,
                range_min_m=proj.range_min,
                range_max_m=proj.range_max,
            )

            if pkt.status_flags & STATUS_360_SPIN_ACTIVE:
                saw_spin_active = True
            elif saw_spin_active:
                spin_completed = True
                break
            time.sleep(0.025)

        self.assertTrue(saw_spin_active)
        self.assertTrue(spin_completed)

        unknown_cnt, free_cnt, occ_cnt = mapper.count_cell_states()
        self.assertLessEqual(unknown_cnt + free_cnt + occ_cnt, mapper.width_cells * mapper.height_cells)
        self.assertGreater(free_cnt, 250)
        self.assertGreater(occ_cnt, 15)

        self.sim.set_pose(-0.65, 0.45, -1.1)
        home_ctrl = FallbackReturnHomeController(0.0, 0.0, 0.0)
        home_ctrl.start(0.0, 0.0, 0.0)
        reached_home = False
        deadline = time.monotonic() + 7.5
        home_pkt: RoverToPcTelemetry | None = None
        while time.monotonic() < deadline:
            home_pkt = self._recv_latest_telemetry()
            proj = projector.project(home_pkt.active_tof_cells(), tof_resolution=home_pkt.tof_resolution)
            v_cmd, w_cmd, done = home_ctrl.compute_cmd(
                home_pkt.odom_x_m,
                home_pkt.odom_y_m,
                home_pkt.odom_yaw_rad,
                proj,
            )
            self._send_packet(
                PcToRoverCmd(
                    seq=seq,
                    mode=MODE_ROS2_NAV,
                    linear_vel_mps=v_cmd,
                    angular_vel_radps=w_cmd,
                ).pack()
            )
            seq += 1
            if done:
                reached_home = True
                break
            time.sleep(0.025)

        self.assertTrue(reached_home)
        assert home_pkt is not None
        self.assertLess(math.hypot(home_pkt.odom_x_m, home_pkt.odom_y_m), 0.10)
        self.assertLess(abs(home_pkt.odom_yaw_rad), 0.10)

        self.sim.set_pose(0.55, -0.35, 0.8)
        self._send_packet(S3ToRoverCmd(seq=1, mode=MODE_ROS2_NAV, flags=S3_FLAG_RETURN_HOME).pack())
        deadline = time.monotonic() + 6.5
        while time.monotonic() < deadline:
            home_pkt = self._recv_latest_telemetry()
            if math.hypot(home_pkt.odom_x_m, home_pkt.odom_y_m) < 0.09 and abs(home_pkt.odom_yaw_rad) < 0.08:
                break
            time.sleep(0.03)
        assert home_pkt is not None
        self.assertLess(math.hypot(home_pkt.odom_x_m, home_pkt.odom_y_m), 0.10)

        self._send_packet(PcToRoverCmd(seq=seq, mode=MODE_ESTOP, cmd_flags=CMD_FLAG_ESTOP).pack())
        time.sleep(0.08)
        estop_pkt = self._recv_latest_telemetry()
        self.assertEqual(estop_pkt.mode, MODE_ESTOP)
        self.assertTrue(bool(estop_pkt.status_flags & STATUS_ESTOP_ACTIVE))
        self.assertAlmostEqual(estop_pkt.linear_vel_mps, 0.0, places=3)

    def test_standalone_cli_module_execution(self) -> None:
        p1 = _find_free_udp_port()
        p2 = _find_free_udp_port()
        env = dict(**__import__("os").environ)
        env["PYTHONPATH"] = str(BRIDGE_SRC)
        proc = subprocess.run(
            [
                sys.executable,
                "-m",
                "rover2wd_bridge.mock_rover_sim",
                "--cmd-host",
                "127.0.0.1",
                "--cmd-port",
                str(p1),
                "--telem-port",
                str(p2),
                "--duration",
                "0.20",
            ],
            env=env,
            capture_output=True,
            text=True,
            timeout=10,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)

    def test_correlative_scan_matcher_recovers_pose_drift(self) -> None:
        from rover2wd_bridge.fallback_mapper import CorrelativeScanMatcher2D

        mapper = FallbackOccupancyMapper()
        proj = TofFrustumProjector()
        csm = CorrelativeScanMatcher2D(min_map_occ_cells=6, min_hit_rays=4)

        # Build L-corner walls from true pose (0.0, 0.0, 0.0) and (0.0, 0.0, +pi/2)
        scan_front = proj.project([1000] * 64, tof_resolution=ROVER2WD_TOF_CELLS_8X8)
        for _ in range(4):
            mapper.integrate_scan(0.0, 0.0, 0.0, scan_front.scan_ranges, scan_front.angle_min, scan_front.angle_increment)
            mapper.integrate_scan(0.0, 0.0, math.pi * 0.5, scan_front.scan_ranges, scan_front.angle_min, scan_front.angle_increment)

        # Perturb prior pose by (+0.04m, -0.04m, +2.5 deg) while sensor actually sees wall from (0.0, 0.0, 0.0)
        drifted_x, drifted_y, drifted_yaw = 0.04, -0.04, math.radians(2.5)
        mx, my, myaw, matched = csm.match_scan(
            mapper,
            drifted_x,
            drifted_y,
            drifted_yaw,
            scan_front.scan_ranges,
            scan_front.angle_min,
            scan_front.angle_increment,
            front_us_mm=970,
        )
        self.assertTrue(matched)
        self.assertLess(abs(mx), abs(drifted_x) + 1e-4)
        self.assertLess(abs(myaw), abs(drifted_yaw) + 1e-4)

    def test_ferrolho_ransac_svd_flat_square_and_depth_32x32_and_frontier(self) -> None:
        import numpy as np
        from pathlib import Path
        import tempfile
        from rover2wd_bridge.tof_3d_scanner import RAY_LUT_8X8, Tof3DScanner
        from rover2wd_bridge.fallback_mapper import FrontierExplorer2D

        scanner = Tof3DScanner()
        rng = np.random.default_rng(7)
        # Synthetic L-corner: left 4 cols hit North/Front wall x = 1.10m, right 4 cols hit angled wall
        mm = []
        for idx in range(64):
            c = idx % 8
            rx, ry, _rz = RAY_LUT_8X8[idx]
            if c < 4:
                d_m = 1.10 / max(0.2, rx)
            else:
                d_m = 1.45 / max(0.2, (0.707 * rx - 0.707 * ry))
            noise = float(rng.normal(0.0, 0.008))
            mm.append(int(round(max(80.0, (d_m + noise) * 1000.0))))
        # Add 4 bad outlier spikes
        mm[0] = 350
        mm[9] = 2800
        mm[62] = 3999

        for _ in range(3):
            res = scanner.process_frame(
                tof_mm=mm,
                tof_resolution=64,
                pose_x_m=0.0,
                pose_y_m=0.0,
                pose_yaw_rad=0.0,
                roll_deg=0.0,
                pitch_deg=0.0,
                tof_pitch_deg=0.0,
                linear_vel_mps=0.0,
                angular_vel_radps=0.0,
            )

        self.assertGreaterEqual(len(res["live_planes"]), 1)
        self.assertGreaterEqual(len(scanner.surfel_map.surfels), 1)
        self.assertEqual(len(res["depth_16x16_mm"]), 256)
        self.assertIsNotNone(scanner.latest_depth_32x32_m)
        self.assertEqual(scanner.latest_depth_32x32_m.shape, (32, 32))
        self.assertLess(res["live_planes"][0]["rms"], 0.03)
        self.assertEqual(len(res["live_planes"][0]["corners"]), 4)

        with tempfile.TemporaryDirectory() as tmp:
            glb_p = Path(tmp) / "room.glb"
            scanner.surfel_map.export_mesh(glb_p, fmt="glb")
            self.assertTrue(glb_p.exists() and glb_p.stat().st_size > 100)

        # FrontierExplorer2D picks free-adjacent unknown cluster & returns None once map closed
        mapper = FallbackOccupancyMapper()
        proj = TofFrustumProjector()
        explorer = FrontierExplorer2D(min_cluster_cells=3)
        open_scan = proj.project([2200] * 64, tof_resolution=ROVER2WD_TOF_CELLS_8X8)
        mapper.integrate_scan(0.0, 0.0, 0.0, open_scan.scan_ranges, open_scan.angle_min, open_scan.angle_increment)
        nxt = explorer.pick_next_frontier(mapper, 0.0, 0.0)
        self.assertIsNotNone(nxt)
        self.assertGreater(nxt[2], 0)


if __name__ == "__main__":
    unittest.main()
