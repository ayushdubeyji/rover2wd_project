import asyncio
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import unittest
import urllib.request

from PIL import Image
import websockets

DASHBOARD_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = DASHBOARD_DIR.parent
SCRIPTS_DIR = PROJECT_ROOT / "scripts"
ASSETS_DIR = DASHBOARD_DIR / "assets"


def find_free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


async def recv_until(ws, predicate, timeout_s: float = 4.0) -> dict:
    deadline = time.monotonic() + timeout_s
    last_msg = {}
    while time.monotonic() < deadline:
        rem = max(0.05, deadline - time.monotonic())
        raw = await asyncio.wait_for(ws.recv(), timeout=rem)
        msg = json.loads(raw)
        last_msg = msg
        if predicate(msg):
            return msg
    raise AssertionError(f"Timed out waiting for WS predicate; last message={last_msg}")


class TestDashboardEndToEnd(unittest.TestCase):
    proc: subprocess.Popen | None = None
    http_port: int = 0
    base_url: str = ""
    ws_url: str = ""

    @classmethod
    def setUpClass(cls) -> None:
        cls.http_port = find_free_tcp_port()
        cls.base_url = f"http://127.0.0.1:{cls.http_port}"
        cls.ws_url = f"ws://127.0.0.1:{cls.http_port}/ws"

        cmd = [
            sys.executable,
            str(DASHBOARD_DIR / "server.py"),
            "--host",
            "127.0.0.1",
            "--port",
            str(cls.http_port),
            "--sim",
            "--standalone",
            "--cmd-port",
            "0",
            "--telem-port",
            "0",
        ]
        cls.proc = subprocess.Popen(
            cmd,
            cwd=str(PROJECT_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )

        ready = False
        for _ in range(60):
            if cls.proc.poll() is not None:
                out = cls.proc.stdout.read() if cls.proc.stdout else ""
                raise RuntimeError(f"server.py exited early ({cls.proc.returncode}):\n{out}")
            try:
                with urllib.request.urlopen(f"{cls.base_url}/api/health", timeout=0.5) as resp:
                    data = json.loads(resp.read().decode("utf-8"))
                    if resp.status == 200 and data.get("connected"):
                        ready = True
                        break
            except Exception:
                pass
            time.sleep(0.1)

        if not ready:
            cls.tearDownClass()
            raise RuntimeError("Timed out waiting for simulated server health & UDP link")

    @classmethod
    def tearDownClass(cls) -> None:
        if cls.proc is not None:
            if cls.proc.poll() is None:
                cls.proc.terminate()
                try:
                    cls.proc.wait(timeout=4.0)
                except subprocess.TimeoutExpired:
                    cls.proc.kill()
                    cls.proc.wait(timeout=2.0)
            if cls.proc.stdout is not None:
                cls.proc.stdout.close()
            cls.proc = None

    def test_01_http_static_and_ota_endpoints(self) -> None:
        with urllib.request.urlopen(f"{self.base_url}/", timeout=2.0) as resp:
            html = resp.read().decode("utf-8")
            self.assertEqual(resp.status, 200)
            self.assertIn("mapCanvas", html)
            self.assertIn("tofHeatmapGrid", html)
            self.assertIn("estopBtn", html)
            for elem_id in (
                "pwmPreset85Btn",
                "pwmPreset95Btn",
                "pwmWarnBadge",
                "estopDistSlider",
                "wheelTrackInput",
                "encSlotsInput",
                "invertLeftToggle",
                "invertRightToggle",
                "i2c1MhzToggle",
                "singleEncToggle",
                "clearMapBtn",
                "clearFrontUsVal",
                "clearRearVal",
                "serialPortSelect",
            ):
                self.assertIn(elem_id, html)

        with urllib.request.urlopen(f"{self.base_url}/api/serial_ports", timeout=2.0) as resp:
            sp = json.loads(resp.read().decode("utf-8"))
            self.assertEqual(resp.status, 200)
            self.assertTrue(sp["ok"])
            self.assertIsInstance(sp["ports"], list)

        with urllib.request.urlopen(f"{self.base_url}/static/app.js", timeout=2.0) as resp:
            js = resp.read().decode("utf-8")
            self.assertEqual(resp.status, 200)
            self.assertIn(".blur()", js)
            self.assertIn("scan_360", js)
            self.assertIn("return_home", js)
            self.assertIn("clear_map", js)

        ota_req = urllib.request.Request(
            f"{self.base_url}/api/ota?target=127.0.0.1",
            data=b"\xE9\x04\x02\x20FAKE_ESP32_BIN_IMAGE",
            headers={"Content-Type": "application/octet-stream", "X-Filename": "rover2wd.bin"},
            method="POST",
        )
        with urllib.request.urlopen(ota_req, timeout=2.0) as resp:
            ota_res = json.loads(resp.read().decode("utf-8"))
            self.assertTrue(ota_res["ok"])
            self.assertTrue(ota_res["simulated"])

    def test_02_websocket_map_pose_modes_scan_estop_home_and_tuning(self) -> None:
        async def scenario() -> None:
            async with websockets.connect(self.ws_url) as ws:
                init_telem = await recv_until(ws, lambda m: m.get("type") == "telemetry" and m.get("connected"))
                self.assertEqual(init_telem["tof_grid_dim"], 8)
                self.assertEqual(len(init_telem["tof_mm"]), 64)
                self.assertEqual(init_telem["wifi_channel"], 6)
                self.assertTrue(init_telem["espnow_ready"])
                self.assertEqual(init_telem["tuning"]["max_pwm_pct"], 85)
                self.assertTrue(init_telem["tuning"]["invert_left"])
                self.assertFalse(init_telem["tuning"]["use_magnetometer"])
                self.assertNotEqual(init_telem["aux_sensors"]["sensor_mask"] & 0x01, 0)
                self.assertNotEqual(init_telem["aux_sensors"]["sensor_mask"] & 0x04, 0)

                init_map = await recv_until(ws, lambda m: m.get("type") == "map")
                self.assertEqual(init_map["width"], 200)
                self.assertEqual(init_map["height"], 200)
                self.assertAlmostEqual(init_map["resolution"], 0.04)
                self.assertEqual(len(init_map["data"]), 40000)

                x0 = init_telem["pose"]["x"]
                y0 = init_telem["pose"]["y"]

                await ws.send(json.dumps({"cmd": "set_mode", "mode": 1}))
                ack_mode = await recv_until(ws, lambda m: m.get("type") == "ack" and m.get("cmd") == "set_mode")
                self.assertTrue(ack_mode["ok"])

                moved_telem = await recv_until(
                    ws,
                    lambda m: (
                        m.get("type") == "telemetry"
                        and m.get("mode") == 1
                        and math.hypot(m["pose"]["x"] - x0, m["pose"]["y"] - y0) > 0.06
                    ),
                    timeout_s=4.5,
                )
                self.assertGreater(moved_telem["encoders"]["left_ticks"] + moved_telem["encoders"]["right_ticks"], 0)

                yaw_before_spin = moved_telem["pose"]["yaw"]
                await ws.send(json.dumps({"cmd": "scan_360"}))
                spin_telem = await recv_until(
                    ws,
                    lambda m: (
                        m.get("type") == "telemetry"
                        and m["status"]["spin_360_active"]
                        and abs(m["pose"]["yaw"] - yaw_before_spin) > 0.18
                    ),
                    timeout_s=4.0,
                )
                self.assertTrue(spin_telem["status"]["spin_360_active"])

                updated_map = await recv_until(
                    ws,
                    lambda m: m.get("type") == "map" and (m["stats"]["free"] + m["stats"]["occupied"]) > 20,
                    timeout_s=3.5,
                )
                self.assertGreater(updated_map["stats"]["free"], 10)

                await ws.send(json.dumps({"cmd": "estop"}))
                estop_telem = await recv_until(
                    ws,
                    lambda m: m.get("type") == "telemetry" and m["status"]["estop_active"] and m["mode"] == 255,
                    timeout_s=2.5,
                )
                self.assertFalse(estop_telem["status"]["spin_360_active"])

                await ws.send(json.dumps({"cmd": "clear_estop", "mode": 0}))
                cleared_telem = await recv_until(
                    ws,
                    lambda m: m.get("type") == "telemetry" and (not m["status"]["estop_active"]) and m["mode"] == 0,
                    timeout_s=2.5,
                )
                self.assertEqual(cleared_telem["mode"], 0)

                await ws.send(json.dumps({"cmd": "nav_goal", "x": 0.65, "y": -0.35}))
                goal_telem = await recv_until(
                    ws,
                    lambda m: (
                        m.get("type") == "telemetry"
                        and m["mode"] == 3
                        and m.get("nav_goal") is not None
                        and m["nav_goal"]["source"] == "nav_goal"
                    ),
                    timeout_s=2.5,
                )
                self.assertAlmostEqual(goal_telem["nav_goal"]["x"], 0.65, places=2)

                await ws.send(json.dumps({"cmd": "return_home"}))
                home_telem = await recv_until(
                    ws,
                    lambda m: (
                        m.get("type") == "telemetry"
                        and m.get("nav_goal") is not None
                        and m["nav_goal"]["source"] == "return_home"
                    ),
                    timeout_s=2.5,
                )
                self.assertEqual(home_telem["nav_goal"]["x"], 0.0)
                self.assertEqual(home_telem["nav_goal"]["y"], 0.0)

                await ws.send(
                    json.dumps(
                        {
                            "cmd": "tuning",
                            "max_pwm_pct": 95,
                            "left_trim_pct": -4,
                            "right_trim_pct": 5,
                            "scurve_kp": 1.15,
                            "tof_pitch_deg": 3.5,
                        }
                    )
                )
                tuned_telem = await recv_until(
                    ws,
                    lambda m: (
                        m.get("type") == "telemetry"
                        and m["tuning"]["max_pwm_pct"] == 95
                        and not m["status"]["use_mag"]
                    ),
                    timeout_s=2.5,
                )
                self.assertEqual(tuned_telem["tuning"]["left_trim_pct"], -4)
                self.assertEqual(tuned_telem["tuning"]["right_trim_pct"], 5)
                self.assertAlmostEqual(tuned_telem["tuning"]["scurve_kp"], 1.15, places=2)
                self.assertAlmostEqual(tuned_telem["tuning"]["tof_pitch_deg"], 3.5, places=1)
                self.assertTrue(tuned_telem["tuning"]["invert_left"])
                self.assertFalse(tuned_telem["tuning"]["use_magnetometer"])

                await ws.send(json.dumps({"cmd": "clear_map"}))
                clear_ack = await recv_until(ws, lambda m: m.get("type") == "ack" and m.get("cmd") == "clear_map")
                self.assertTrue(clear_ack["ok"])

                await ws.send(json.dumps({"cmd": "map_source", "source": "slam"}))
                slam_req_map = await recv_until(
                    ws,
                    lambda m: m.get("type") == "map" and m.get("requested_source") == "slam",
                    timeout_s=2.5,
                )
                self.assertEqual(slam_req_map["source"], "fallback")

                await ws.send(json.dumps({"cmd": "semi_auto_drive", "throttle_permille": 650, "steer_permille": 120}))
                semi_telem = await recv_until(
                    ws,
                    lambda m: m.get("type") == "telemetry" and m.get("mode") == 2 and m["velocity"]["linear_mps"] > 0.05,
                    timeout_s=2.5,
                )
                self.assertEqual(semi_telem["mode"], 2)

                await ws.send(json.dumps({"cmd": "manual_drive", "throttle_permille": 0, "steer_permille": 0}))
                manual_ack = await recv_until(ws, lambda m: m.get("type") == "ack" and m.get("cmd") == "manual_drive")
                self.assertTrue(manual_ack["ok"])

                await ws.send(json.dumps({"cmd": "zero_odom"}))
                zero_ack = await recv_until(ws, lambda m: m.get("type") == "ack" and m.get("cmd") == "zero_odom")
                self.assertTrue(zero_ack["ok"])

                await ws.send(json.dumps({"cmd": "switch_runtime", "sim": False, "rover_ip": "192.168.0.222"}))
                live_ack = await recv_until(ws, lambda m: m.get("type") == "ack" and m.get("cmd") == "switch_runtime")
                self.assertTrue(live_ack["ok"])
                live_telem = await recv_until(
                    ws,
                    lambda m: m.get("type") == "telemetry" and m.get("runtime_mode") == "udp_live",
                    timeout_s=2.5,
                )
                self.assertEqual(live_telem["rover_ip"], "192.168.0.222")

                await ws.send(json.dumps({"cmd": "switch_runtime", "sim": True}))
                sim_ack = await recv_until(ws, lambda m: m.get("type") == "ack" and m.get("cmd") == "switch_runtime")
                self.assertTrue(sim_ack["ok"])
                sim_telem = await recv_until(
                    ws,
                    lambda m: m.get("type") == "telemetry" and m.get("runtime_mode") == "sim" and m.get("connected"),
                    timeout_s=3.5,
                )
                self.assertTrue(sim_telem["connected"])

        asyncio.run(scenario())

    def test_03_icons_launchers_and_desktop_shortcuts(self) -> None:
        svg_path = ASSETS_DIR / "rover_icon.svg"
        png_path = ASSETS_DIR / "rover_icon.png"
        ico_path = ASSETS_DIR / "rover_icon.ico"

        self.assertTrue(svg_path.is_file())
        self.assertIn("<svg", svg_path.read_text(encoding="utf-8"))

        self.assertTrue(png_path.is_file())
        with Image.open(png_path) as im:
            self.assertEqual(im.size, (256, 256))
            self.assertEqual(im.format, "PNG")

        self.assertTrue(ico_path.is_file())
        with Image.open(ico_path) as ico_im:
            self.assertEqual(ico_im.format, "ICO")

        linux_launch = SCRIPTS_DIR / "launch_rover_station.sh"
        linux_desktop = SCRIPTS_DIR / "Rover2WD-Control.desktop"
        linux_install = SCRIPTS_DIR / "install_linux_desktop.sh"
        sync_script = SCRIPTS_DIR / "sync_to_ubuntu_host.py"
        win_ps1 = SCRIPTS_DIR / "launch_rover_station.ps1"
        win_bat = SCRIPTS_DIR / "launch_rover_station.bat"

        for p in (linux_launch, linux_desktop, linux_install, sync_script, win_ps1, win_bat):
            self.assertTrue(p.is_file(), f"Missing {p}")

        for unix_file in (linux_launch, linux_desktop, linux_install):
            self.assertNotIn(b"\r\n", unix_file.read_bytes(), f"CRLF found in {unix_file}")

        install_text = linux_install.read_text(encoding="utf-8")
        self.assertIn("rover_icon.png", install_text)
        self.assertIn("metadata::trusted true", install_text)
        self.assertIn(".local/share/applications/rover2wd-control.desktop", install_text)

        launch_sh_text = linux_launch.read_text(encoding="utf-8")
        self.assertIn("/opt/ros/*/setup.bash", launch_sh_text)
        self.assertIn("trap cleanup EXIT INT TERM", launch_sh_text)

        if os.name == "nt":
            lnk_path = Path(os.path.expanduser("~")) / "Desktop" / "Rover2WD Control.lnk"
            self.assertTrue(lnk_path.is_file(), f"Missing Windows Desktop shortcut {lnk_path}")
            self.assertGreater(lnk_path.stat().st_size, 100)

    def test_04_sync_script_safety_and_syntax(self) -> None:
        sys.path.insert(0, str(SCRIPTS_DIR))
        import sync_to_ubuntu_host

        with self.assertRaises(ValueError):
            sync_to_ubuntu_host.sync_and_deploy("192.168.0.112", "ayush", None, 0)

    def test_05_zero_clash_idle_tx_and_s3_mode_sync(self) -> None:
        sys.path.insert(0, str(DASHBOARD_DIR))
        import server
        from rover2wd_bridge.protocol_codec import (
            AUX_SENS_L0X_REAR,
            MODE_HIGH_SPEED_SCURVE,
            RoverToAuxSensors,
            RoverToPcTelemetry,
        )

        class _FakeSerial:
            def __init__(self, rx_bytes: bytes) -> None:
                self._buf = bytearray(rx_bytes)
                self.tx_writes: list[bytes] = []

            @property
            def in_waiting(self) -> int:
                return len(self._buf)

            def read(self, n: int) -> bytes:
                out = bytes(self._buf[:n])
                del self._buf[:n]
                return out

            def write(self, data: bytes) -> int:
                self.tx_writes.append(bytes(data))
                return len(data)

            def close(self) -> None:
                pass

        telem_s3 = RoverToPcTelemetry(seq=11, timestamp_ms=1000, mode=MODE_HIGH_SPEED_SCURVE)
        aux_pkt = RoverToAuxSensors(seq=3, rear_mm=210, sensor_mask=AUX_SENS_L0X_REAR)
        fake_ser = _FakeSerial(b"[ROVER] Booting...\r\n" + telem_s3.pack() + aux_pkt.pack())

        st = server.SharedDashboardState("serial_live", "rover2wd.local", serial_port="COM_FAKE")
        rt = server.StandaloneUdpRuntime(st, "127.0.0.1", cmd_port=0, telem_port=0, enable_sim=False, auto_serial=False)
        rt.enable_serial = True
        rt._serial_conn = fake_ser

        rt.poll_rx()
        self.assertEqual(rt._desired_mode, MODE_HIGH_SPEED_SCURVE)
        self.assertEqual(st.mode, MODE_HIGH_SPEED_SCURVE)
        self.assertEqual(st.rear_mm, 210)
        self.assertTrue(st.connected)

        for _ in range(5):
            rt.transmit_tick()
        self.assertEqual(len(fake_ser.tx_writes), 0)

        ok, _ = rt.handle_command("manual_drive", {"throttle_permille": 500, "steer_permille": 0})
        self.assertTrue(ok)
        self.assertGreater(len(fake_ser.tx_writes), 0)

    def test_06_udp_lan_discovery_and_dynamic_rover_ip(self) -> None:
        sys.path.insert(0, str(DASHBOARD_DIR))
        import json
        import socket
        import server
        from rover2wd_bridge.protocol_codec import RoverToPcTelemetry

        st = server.SharedDashboardState("udp_live", "192.168.0.55")
        disc = server.LanDiscoveryResponder(st, http_port=8080, discovery_port=0)
        rt = server.StandaloneUdpRuntime(st, "192.168.0.55", cmd_port=0, telem_port=0, enable_sim=False, auto_serial=False)
        probe_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            disc.open()
            self.assertIsNotNone(disc.bound_port)
            probe_sock.settimeout(1.5)
            probe_sock.sendto(b"ROVER2WD_DISCOVER", ("127.0.0.1", int(disc.bound_port)))
            disc.poll()
            reply, _ = probe_sock.recvfrom(1024)
            info = json.loads(reply.decode("utf-8"))
            self.assertEqual(info["service"], "rover2wd_dashboard")
            self.assertEqual(info["http_port"], 8080)
            self.assertEqual(info["vio_port"], 8443)
            self.assertEqual(info["rover_ip"], "192.168.0.55")

            rt.open()
            assert rt._rx_sock is not None
            telem_port = rt._rx_sock.getsockname()[1]
            pkt = RoverToPcTelemetry(seq=7, timestamp_ms=500).pack()
            tx_sock.sendto(pkt, ("127.0.0.1", telem_port))
            rt.poll_rx()
            self.assertEqual(rt.rover_ip, "127.0.0.1")
            self.assertEqual(st.rover_ip, "127.0.0.1")
        finally:
            tx_sock.close()
            probe_sock.close()
            rt.close()
            disc.close()

    def test_07_scene_3d_s3_map_and_auto_map_mode(self) -> None:
        sys.path.insert(0, str(DASHBOARD_DIR))
        import struct
        from fastapi.testclient import TestClient
        import server

        app = server.create_dashboard_app(enable_sim=True, cmd_port=0, telem_port=0, discovery_port=None, vio_ws_url=None)
        with TestClient(app) as client:
            r_map = client.get("/api/s3_map")
            self.assertEqual(r_map.status_code, 200)
            blob = r_map.content
            self.assertEqual(len(blob), 28 + 1024)
            hdr = struct.unpack("<4sHHhhHhHhhhHH", blob[:28])
            self.assertEqual(hdr[0], b"S3MP")
            self.assertEqual((hdr[1], hdr[2]), (64, 64))

            r_glb = client.get("/api/export_3d?fmt=glb")
            self.assertEqual(r_glb.status_code, 200)
            self.assertGreater(len(r_glb.content), 100)

            with client.websocket_connect("/ws") as ws:
                ws.send_text(json.dumps({"cmd": "set_mode", "mode": 6}))
                got_mode = False
                got_scene3d = False
                for _ in range(45):
                    msg = json.loads(ws.receive_text())
                    if msg.get("type") == "telemetry" and msg.get("mode") == 6:
                        self.assertIn("imu_quat", msg)
                        self.assertEqual(msg.get("mode_name"), "AUTO_MAP")
                        got_mode = True
                    elif msg.get("type") == "scene_3d":
                        self.assertIn("walls_3d", msg)
                        self.assertIn("tsdf_mesh", msg)
                        self.assertIn("parallax_pts", msg)
                        self.assertIn("imu_fusion", msg)
                        got_scene3d = True
                    if got_mode and got_scene3d:
                        break
                self.assertTrue(got_mode)
                self.assertTrue(got_scene3d)

    def test_08_s3_bridge_serial_framing_and_http_fallback(self) -> None:
        sys.path.insert(0, str(DASHBOARD_DIR))
        import server
        from rover2wd_bridge.protocol_codec import (
            PKT_ESPNOW_ROVER_AUX,
            ROVER2WD_ESPNOW_MAGIC,
            RoverToAuxSensors,
            RoverToS3Telemetry,
            RoverToS3TofGrid,
            SerialPacketFramer,
            PcToRoverCmd,
        )
        from rover2wd_bridge.serial_transport import _score_port

        self.assertGreaterEqual(_score_port("COM14", "USB JTAG/serial debug unit", "USB VID:PID=303A:1001"), 12)
        self.assertLess(_score_port("COM20", "USB Serial Device", "USB VID:PID=303A:4003 SER=S3ZERO-A7-PTT-001"), 0)

        t_pkt = RoverToS3Telemetry(
            seq=19,
            x_mm=240,
            y_mm=-120,
            yaw_cdeg=4500,
            mode=6,
            wifi_channel=3,
            status_flags=0x13,
            battery_pct=88,
            battery_mv=7920,
            linear_vel_mms=180,
            angular_vel_dps10=45,
            min_front_mm=720,
            left_clear_mm=900,
            right_clear_mm=850,
        ).pack()
        g_pkt = RoverToS3TofGrid(
            seq=11,
            resolution=64,
            imu_i2c_addr=0x68,
            mag_i2c_addr=0x0D,
            i2c_dev_count=3,
            enc_left_ticks_lo=120,
            enc_right_ticks_lo=135,
            pitch_cdeg=150,
            roll_cdeg=-100,
            cells_2cm=[50] * 64,
        ).pack()
        a_pkt = RoverToAuxSensors(
            seq=5,
            rear_mm=650,
            side_left_mm=820,
            magic=ROVER2WD_ESPNOW_MAGIC,
            pkt_type=PKT_ESPNOW_ROVER_AUX,
        ).pack()

        framer = SerialPacketFramer()
        mixed = b"[ENC] Diag OK\r\n" + t_pkt + b"LOG\n" + g_pkt + a_pkt
        out = framer.feed(mixed)
        self.assertEqual(len(out), 3)
        self.assertIsInstance(out[0], RoverToS3Telemetry)
        self.assertIsInstance(out[1], RoverToS3TofGrid)
        self.assertIsInstance(out[2], RoverToAuxSensors)

        st = server.SharedDashboardState("udp_live", "192.168.0.155")
        rt = server.StandaloneUdpRuntime(st, "192.168.0.155", cmd_port=0, telem_port=0, enable_sim=False, auto_serial=False)
        try:
            rt.open()
            n_rx = rt.ingest_http_bytes(t_pkt + g_pkt + a_pkt, "192.168.0.155", "rover2wd_s3")
            self.assertEqual(n_rx, 3)
            rt.poll_rx()
            snap = st.snapshot_telemetry()
            self.assertTrue(snap["connected"])
            self.assertEqual(snap["mode"], 6)
            self.assertEqual(snap["tof_mm"][0], 1000)
            self.assertEqual(snap["aux_sensors"]["rear_mm"], 650)

            rt._last_udp_rx_mono = 0.0
            rt._send_packet(PcToRoverCmd(seq=1, mode=6).pack())
            self.assertGreaterEqual(len(rt._http_cmd_queue), 1)
        finally:
            rt.close()

    def test_09_imu_parallax_tsdf_walls_and_surface_extraction(self) -> None:
        import math
        import tempfile
        from rover2wd_bridge.tof_3d_scanner import Tof3DScanner, build_ray_lut

        scanner = Tof3DScanner()
        rays = build_ray_lut(8, 45.0)
        for k in range(85):
            omega = 1.20
            yaw = k * omega * 0.05
            px = 0.12 * math.cos(yaw)
            py = 0.12 * math.sin(yaw)
            cy, sy = math.cos(yaw), math.sin(yaw)
            ox, oy, oz = px + 0.05 * cy, py + 0.05 * sy, 0.155
            tof = []
            for idx in range(64):
                dx, dy, dz = float(rays[idx, 0]), float(rays[idx, 1]), float(rays[idx, 2])
                wx, wy = dx * cy - dy * sy, dx * sy + dy * cy
                ts = []
                for b in (-1.2, 1.2):
                    if abs(wx) > 1e-4 and (b - ox) / wx > 0.1:
                        ts.append((b - ox) / wx)
                    if abs(wy) > 1e-4 and (b - oy) / wy > 0.1:
                        ts.append((b - oy) / wy)
                dist = min(ts) if ts else 2.5
                zh = oz + dz * dist
                tof.append(int(dist * 1000) if 0.02 < zh < 0.72 and dist < 3.0 else 0)
            scanner.process_frame(
                tof_mm=tof,
                tof_resolution=8,
                pose_x_m=px,
                pose_y_m=py,
                pose_yaw_rad=yaw,
                gyro_xyz_radps=(0.0, 0.0, omega),
                accel_xyz_mps2=(0.0, 0.0, 9.80665),
                dt_sec=0.05,
                linear_vel_mps=0.14,
                angular_vel_radps=omega,
                fuse_into_map=True,
            )

        # Stationary settle frames should engage ZUPT
        for _ in range(5):
            scanner.process_frame(
                tof_mm=[1100] * 64,
                tof_resolution=8,
                pose_x_m=0.12,
                pose_y_m=0.0,
                pose_yaw_rad=0.0,
                gyro_xyz_radps=(0.0, 0.0, 0.0),
                accel_xyz_mps2=(0.0, 0.0, 9.80665),
                dt_sec=0.05,
                fuse_into_map=False,
            )

        snap = scanner.snapshot_scene_3d(max_surfels=120)
        self.assertTrue(snap["imu_fusion"]["zupt"])
        self.assertGreaterEqual(len(snap["walls_3d"]), 3)
        self.assertGreater(len(snap["tsdf_mesh"]["v"]), 300)
        self.assertGreater(len(snap["tsdf_mesh"]["i"]), 150)
        self.assertGreater(len(snap["parallax_pts"]), 30)
        with tempfile.TemporaryDirectory() as td:
            glb = scanner.surfel_map.export_mesh(Path(td) / "room.glb", fmt="glb")
            self.assertGreater(glb.stat().st_size, 1000)

        # Verify 180-deg opposite ToF mount projects hits at -X_world when yaw=0
        from rover2wd_bridge.tof_processing import TofFrustumProjector
        proj_180 = TofFrustumProjector(mount_yaw_deg=180.0).project([1000] * 64, tof_resolution=64)
        avg_x = sum(p[0] for p in proj_180.points_base) / max(1, len(proj_180.points_base))
        self.assertLess(avg_x, -0.8)
        sc_180 = Tof3DScanner(tof_yaw_deg=180.0)
        sc_180.process_frame([1000] * 64, 8, pose_x_m=0.0, pose_y_m=0.0, pose_yaw_rad=0.0)
        self.assertEqual(sc_180.snapshot_scene_3d()["tof_yaw_deg"], 180.0)
        pts_180 = sc_180.latest_parallax_pts
        self.assertGreater(len(pts_180), 0)
        self.assertLess(sum(p[0] for p in pts_180) / len(pts_180), -0.8)

    def test_10_chassis_pitch_compensation_ekf_delta_and_hallway_aperture(self) -> None:
        import math
        from rover2wd_bridge.fallback_mapper import CorrelativeScanMatcher2D, FallbackOccupancyMapper, PoseEkfSE2
        from rover2wd_bridge.tof_processing import TofFrustumProjector, build_frustum_unit_rays

        # 1) Gravity-aligned floor rejection under 13.5 deg nose-down chassis pitch (+13.5 deg pitch)
        rays, _ = build_frustum_unit_rays(8)
        pitch_rad = math.radians(13.5)
        cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
        floor_mm = []
        for ux, _uy, uz in rays:
            wz = -ux * sp + uz * cp
            floor_mm.append(int(round(0.155 / (-wz) * 1000.0)) if wz < -0.05 else 4000)
        proj_level = TofFrustumProjector(tof_pitch_deg=0.0).project(floor_mm, tof_resolution=64, pitch_deg=13.5)
        self.assertEqual(len(proj_level.points_base), 0)
        self.assertGreater(proj_level.rejected_floor_count, 10)

        # 2) EKF preserves fast 50 deg turn over delayed packets and stays unlocked after scan-match correction
        ekf = PoseEkfSE2()
        ekf.step(0.04, 0.0, 0.0, 0.0, imu_yaw_rad=0.0, odom_x_m=0.0, odom_y_m=0.0, odom_yaw_rad=0.0)
        _, _, yaw_turn = ekf.step(0.25, 0.0, 0.0, 0.0, imu_yaw_rad=0.90, odom_x_m=0.0, odom_y_m=0.0, odom_yaw_rad=0.90)
        self.assertGreater(yaw_turn, 0.75)

        px_corr, py_corr, _ = ekf.update_odom_xy(0.50, 0.25, r_xy=0.005)
        self.assertGreater(px_corr, 0.28)
        px_after, py_after, _ = ekf.step(0.04, 0.0, 0.0, 0.0, imu_yaw_rad=0.90, odom_x_m=0.0, odom_y_m=0.0, odom_yaw_rad=0.90)
        self.assertLess(abs(px_after - px_corr), 0.02)
        self.assertLess(abs(py_after - py_corr), 0.02)

        # 3) Aperture guard on single flat wall stops tangential sliding while correcting normal distance
        mapper = FallbackOccupancyMapper()
        for yw in [i * 0.04 for i in range(-20, 21)]:
            mapper.integrate_wall_segment(1.20, yw, 1.20, yw + 0.04, weight=1.5)
        proj = TofFrustumProjector()
        flat_wall_scan = proj.project([1150] * 64, tof_resolution=64)
        csm = CorrelativeScanMatcher2D(min_map_occ_cells=6, min_hit_rays=4)
        mx, my, _myaw, matched = csm.match_scan(
            mapper, 0.06, 0.22, 0.0, flat_wall_scan.scan_ranges, flat_wall_scan.angle_min, flat_wall_scan.angle_increment
        )
        if matched:
            self.assertLess(abs(my - 0.22), 0.025)
            self.assertLess(abs(mx), 0.06)

    def test_11_five_point_slam_and_planar_tof_verification(self) -> None:
        sys.path.insert(0, str(DASHBOARD_DIR))
        import numpy as np
        import server
        from rover2wd_bridge.fallback_mapper import (
            CorrelativeScanMatcher2D,
            FallbackOccupancyMapper,
            KeyframeSubmapSLAM,
            PoseEkfSE2,
            wrap_angle_pi,
        )
        from rover2wd_bridge.protocol_codec import (
            AUX_SENS_US_FRONT,
            ROVER2WD_TOF_CELLS_8X8,
            RoverToAuxSensors,
            RoverToPcTelemetry,
        )
        from rover2wd_bridge.tof_3d_scanner import RAY_LUT_8X8, Tof3DScanner
        from rover2wd_bridge.tof_processing import TofFrustumProjector, _att_rot, _rot_vec

        # 1) Planar optical-axis projection (1.00m flat wall zero corner bowing) + -13.3 deg floor rejection + 60ms delay lookup
        proj = TofFrustumProjector(mount_x_m=0.0, mount_yaw_deg=0.0, mount_z_m=0.155)
        flat_mm = [1000] * 64
        res_flat = proj.project(flat_mm, tof_resolution=ROVER2WD_TOF_CELLS_8X8, roll_deg=0.0, pitch_deg=0.0)
        self.assertEqual(len(res_flat.scan_ranges), 8)
        for col in range(8):
            ang = res_flat.angle_min + col * res_flat.angle_increment
            hx = res_flat.scan_ranges[col] * math.cos(ang)
            self.assertAlmostEqual(hx, 1.00, delta=0.03)

        # At -13.3 deg chassis tilt (180 deg mount), bottom-row floor hits land at z_w ~ 0.00 +/- 0.03 m and are rejected
        proj_rev = TofFrustumProjector(mount_yaw_deg=180.0, mount_z_m=0.155)
        r_body = _att_rot(0.0, math.radians(-13.3), 0.0)
        r_mount = _att_rot(0.0, 0.0, math.pi)
        _, _, mz_w = _rot_vec(r_body, -0.050, 0.0, 0.155)
        floor_cell_mm = []
        for idx, (ux, uy, uz) in enumerate(proj_rev._rays_8):
            row_i = idx // 8
            rx_m, ry_m, rz_m = _rot_vec(r_mount, ux, uy, uz)
            _, _, wz_u = _rot_vec(r_body, rx_m, ry_m, rz_m)
            if row_i >= 5 and wz_u < -0.05:
                d_m = -mz_w / wz_u
                floor_cell_mm.append(max(40, min(3900, int(round(d_m * 1000.0)))))
            else:
                floor_cell_mm.append(4000)
        res_tilt = proj_rev.project(floor_cell_mm, tof_resolution=ROVER2WD_TOF_CELLS_8X8, pitch_deg=-13.3)
        self.assertGreater(res_tilt.rejected_floor_count, 0)
        self.assertTrue(all(math.isinf(rng) or rng >= 1.80 for rng in res_tilt.scan_ranges))

        rt_delay = server.StandaloneUdpRuntime(server.SharedDashboardState("udp_live", "127.0.0.1"), rover_ip="127.0.0.1", enable_sim=False)
        for step_i in range(11):
            t_s = step_i * 0.02
            rt_delay._pose_history.append((t_s, t_s, 0.0, 0.5 * step_i * 0.1))
        _, _, delayed_yaw = rt_delay._lookup_delayed_pose(0.20 - 0.060, 0.20, 0.0, 0.50)
        self.assertAlmostEqual(delayed_yaw, 0.35, delta=0.01)

        # 2) Decoupled odometry: 360 deg turn + 1m x 1m square with frozen/drifted raw odom keeps yaw error < 3 deg
        ekf = PoseEkfSE2()
        ekf.step(0.05, 0.0, 0.0, 0.0, imu_yaw_rad=0.0, odom_x_m=0.0, odom_y_m=0.0, odom_yaw_rad=0.0)
        imu_yaw = 0.0
        for step_i in range(72):
            imu_yaw = wrap_angle_pi((step_i + 1) * (2.0 * math.pi / 72.0))
            ekf.step(0.05, 0.0, 1.745, 1.745, imu_yaw_rad=imu_yaw, odom_x_m=0.0, odom_y_m=0.0, odom_yaw_rad=0.0)
        for side in range(4):
            side_yaw = wrap_angle_pi(side * (math.pi / 2.0))
            for _ in range(20):
                ekf.step(0.05, 1.0, 0.0, 0.0, imu_yaw_rad=side_yaw, odom_x_m=99.0, odom_y_m=-50.0, odom_yaw_rad=0.0)
        yaw_err_rad = abs(wrap_angle_pi(ekf.yaw - (3.0 * math.pi / 2.0)))
        self.assertLess(yaw_err_rad, math.radians(3.0))

        # 3) Parked stationary zero-write test (60s / 1200 frames) + <0.45m ultrasonic isolation
        rt_park = server.StandaloneUdpRuntime(server.SharedDashboardState("udp_live", "127.0.0.1"), rover_ip="127.0.0.1", enable_sim=False)
        rt_park._auto_serial = False
        rt_park._http_link_ip = "127.0.0.1"
        rt_park._http_rx_queue.append(RoverToAuxSensors(seq=1, rear_mm=650, side_left_mm=680, side_right_mm=720, sensor_mask=AUX_SENS_US_FRONT))
        rt_park._http_rx_queue.append(RoverToPcTelemetry(seq=1, timestamp_ms=100, tof_resolution=ROVER2WD_TOF_CELLS_8X8, tof_mm=[1100] * 64))
        rt_park._poll_rx_locked()
        snap_lo = rt_park.mapper._log_odds.copy()
        for idx in range(2, 1202):
            rt_park._http_rx_queue.append(RoverToAuxSensors(seq=idx, rear_mm=700, side_left_mm=620, side_right_mm=710, sensor_mask=AUX_SENS_US_FRONT))
            rt_park._http_rx_queue.append(RoverToPcTelemetry(seq=idx, timestamp_ms=idx * 50, tof_resolution=ROVER2WD_TOF_CELLS_8X8, tof_mm=[950] * 64, linear_vel_mps=0.0, angular_vel_radps=0.0))
            rt_park._poll_rx_locked()
        self.assertEqual(float(np.max(np.abs(rt_park.mapper._log_odds - snap_lo))), 0.0)

        m_iso = FallbackOccupancyMapper()
        m_iso.integrate_ultrasonic_pair(0.0, 0.0, 0.0, 650, 4000, AUX_SENS_US_FRONT, 0)
        self.assertEqual(int(np.count_nonzero(m_iso._log_odds > 0.3)), 0)
        m_iso.integrate_ultrasonic_pair(0.0, 0.0, 0.0, 300, 4000, AUX_SENS_US_FRONT, 0)
        self.assertGreaterEqual(int(np.count_nonzero(m_iso._log_odds > 0.2)), 1)
        self.assertLessEqual(int(np.count_nonzero(m_iso._log_odds > 0.2)), 2)

        # 4) Stop-and-sweep keyframe + corridor PCA observability lock
        m_corr = FallbackOccupancyMapper()
        for xw in [i * 0.04 for i in range(-10, 60)]:
            m_corr.integrate_wall_segment(xw, 0.70, xw + 0.04, 0.70, weight=1.6)
            m_corr.integrate_wall_segment(xw, -0.70, xw + 0.04, -0.70, weight=1.6)
        csm = CorrelativeScanMatcher2D(min_map_occ_cells=6, min_hit_rays=4)
        submap_corr = [(0.1 * i, 0.70) for i in range(1, 15)] + [(0.1 * i, -0.70) for i in range(1, 15)]
        mx_c, my_c, _myaw_c, matched_c = csm.match_submap(m_corr, 0.80, 0.06, 0.0, submap_corr)
        if matched_c:
            self.assertLess(abs(mx_c - 0.80), 0.03)
        kf = KeyframeSubmapSLAM(settle_sec=0.0, sweep_target_rad=math.pi)
        ekf_kf = PoseEkfSE2()
        kf.begin_sweep(0.0, 0.0, 0.0, now=1.0)
        kf.step_cmd(0.0, now=1.01)
        self.assertEqual(kf.state, "SWEEP")
        kf.accumulate_scan(0.0, 0.0, 0.0, res_flat.scan_ranges, res_flat.angle_min, res_flat.angle_increment)
        self.assertGreater(len(kf._local_scans), 0)
        kf.register_and_reset(m_corr, csm, ekf_kf, 0.0, 0.0, 0.0, now=2.0)
        self.assertEqual(kf.keyframe_count, 1)

        # 5) Keyframe-only TSDF & extruded wall alignment
        s3d = Tof3DScanner(tof_yaw_deg=0.0)
        r_unfused = s3d.process_frame(flat_mm, ROVER2WD_TOF_CELLS_8X8, 0.0, 0.0, 0.0, fuse_into_map=False)
        self.assertEqual(int(np.count_nonzero(s3d.tsdf._w > 0)), 0)
        self.assertEqual(r_unfused["walls_3d"], [])

        m_room = FallbackOccupancyMapper()
        for k in range(47):
            ang = k * (2.0 * math.pi / 47.0)
            cy, sy = math.cos(ang), math.sin(ang)
            ox, oy, oz = 0.05 * cy, 0.05 * sy, 0.155
            tof_k = []
            for idx in range(64):
                rx_u, ry_u, rz_u = float(RAY_LUT_8X8[idx, 0]), float(RAY_LUT_8X8[idx, 1]), float(RAY_LUT_8X8[idx, 2])
                wx_u = rx_u * cy - ry_u * sy
                wy_u = rx_u * sy + ry_u * cy
                ts = []
                for b in (-1.0, 1.0):
                    if abs(wx_u) > 1e-4 and (b - ox) / wx_u > 0.1:
                        ts.append((b - ox) / wx_u)
                    if abs(wy_u) > 1e-4 and (b - oy) / wy_u > 0.1:
                        ts.append((b - oy) / wy_u)
                d_s = min(ts) if ts else 2.5
                zh = oz + rz_u * d_s
                tof_k.append(int(round(d_s * 1000.0)) if 0.02 < zh < 0.72 and d_s < 2.2 else 4000)
            p_k = proj.project(tof_k, tof_resolution=ROVER2WD_TOF_CELLS_8X8)
            m_room.integrate_scan(0.0, 0.0, ang, p_k.scan_ranges, p_k.angle_min, p_k.angle_increment, 0.06, 1.80, 0.05 * cy, 0.05 * sy)
            occ_grid_dict = {
                "width": m_room.width_cells,
                "height": m_room.height_cells,
                "resolution": m_room.resolution_m,
                "origin": {"x": m_room.origin_x_m, "y": m_room.origin_y_m},
                "data": m_room.get_occupancy_grid(),
            }
            s3d.process_frame(
                tof_k,
                ROVER2WD_TOF_CELLS_8X8,
                0.0,
                0.0,
                ang,
                linear_vel_mps=0.0,
                angular_vel_radps=0.85,
                gyro_xyz_radps=(0.0, 0.0, 0.85),
                accel_xyz_mps2=(0.0, 0.0, 9.80665),
                occ_grid=occ_grid_dict,
                fuse_into_map=True,
            )
        snap_room = s3d.snapshot_scene_3d()
        self.assertGreater(int(np.count_nonzero(s3d.tsdf._w > 0)), 0)
        self.assertGreaterEqual(len(snap_room["walls_3d"]), 2)
        for wall in snap_room["walls_3d"]:
            mx_w = 0.5 * (float(wall["x0"]) + float(wall["x1"]))
            my_w = 0.5 * (float(wall["y0"]) + float(wall["y1"]))
            self.assertGreater(max(abs(mx_w), abs(my_w)), 0.82)

    def test_12_bidirectional_option_sync_and_streamlined_map_ui(self) -> None:
        sys.path.insert(0, str(DASHBOARD_DIR))
        import server
        from rover2wd_bridge.protocol_codec import (
            CMD_FLAG_EXPLICIT_MODE,
            MODE_AUTO_MAP,
            MODE_HIGH_SPEED_SCURVE,
            MODE_MANUAL,
            PcToRoverCmd,
            RoverToPcTelemetry,
        )

        class _FakeSerial:
            def __init__(self) -> None:
                self._buf = bytearray()
                self.tx_writes: list[bytes] = []

            def push(self, data: bytes) -> None:
                self._buf.extend(data)

            @property
            def in_waiting(self) -> int:
                return len(self._buf)

            def read(self, n: int) -> bytes:
                out = bytes(self._buf[:n])
                del self._buf[:n]
                return out

            def write(self, data: bytes) -> int:
                self.tx_writes.append(bytes(data))
                return len(data)

            def close(self) -> None:
                pass

        fake = _FakeSerial()
        st = server.SharedDashboardState("serial_live", "rover2wd.local", serial_port="COM_FAKE")
        rt = server.StandaloneUdpRuntime(st, "127.0.0.1", cmd_port=0, telem_port=0, enable_sim=False, auto_serial=False)
        rt.enable_serial = True
        rt._serial_conn = fake

        # 1) Dashboard explicitly sets SCURVE -> sends CMD_FLAG_EXPLICIT_MODE burst
        ok, _ = rt.handle_command("set_mode", {"mode": MODE_HIGH_SPEED_SCURVE})
        self.assertTrue(ok)
        self.assertGreater(len(fake.tx_writes), 0)
        cmd_pkt = PcToRoverCmd.unpack(fake.tx_writes[-1])
        self.assertEqual(cmd_pkt.mode, MODE_HIGH_SPEED_SCURVE)
        self.assertTrue(bool(cmd_pkt.cmd_flags & CMD_FLAG_EXPLICIT_MODE))

        # Flush burst and settle rover echo to SCURVE
        for _ in range(3):
            rt.transmit_tick()
        fake.push(RoverToPcTelemetry(seq=20, timestamp_ms=2000, mode=MODE_HIGH_SPEED_SCURVE).pack())
        rt.poll_rx()
        self.assertEqual(rt._desired_mode, MODE_HIGH_SPEED_SCURVE)

        # 2) Even soon after (e.g. 0.35s), S3 switching to AUTO_MAP must sync cleanly to Dashboard
        rt._explicit_mode_ts = server.time.monotonic() - 0.35
        fake.push(RoverToPcTelemetry(seq=21, timestamp_ms=2100, mode=MODE_AUTO_MAP).pack())
        rt.poll_rx()
        self.assertEqual(rt._desired_mode, MODE_AUTO_MAP)
        self.assertEqual(st.mode, MODE_AUTO_MAP)

        # 3) Streamlined map toolbar & viewport bars present cleanly in index.html
        html = (DASHBOARD_DIR / "static" / "index.html").read_text(encoding="utf-8")
        for token in (
            "unified-map-bar",
            "viewport-bar",
            "follow2dBtn",
            "zoomInMapBtn",
            "zoomOutMapBtn",
            "reset3dCamBtn",
        ):
            self.assertIn(token, html)

    def test_13_animal_mode_end_to_end(self) -> None:
        sys.path.insert(0, str(DASHBOARD_DIR))
        from fastapi.testclient import TestClient
        import server
        from rover2wd_bridge.protocol_codec import MODE_ANIMAL

        app = server.create_dashboard_app(enable_sim=True, standalone=True, http_port=0, vio_ws_url=None)
        with TestClient(app) as client:
            with client.websocket_connect("/ws") as ws:
                _ = ws.receive_json()
                _ = ws.receive_json()
                ws.send_json({"cmd": "set_mode", "mode": MODE_ANIMAL})

                animal_telem = None
                moving_seen = False
                deadline = time.monotonic() + 4.0
                while time.monotonic() < deadline:
                    msg = ws.receive_json()
                    if msg.get("type") == "telemetry" and msg.get("mode") == MODE_ANIMAL:
                        animal_telem = msg
                        vel = msg.get("velocity", {})
                        if abs(float(vel.get("linear_mps", 0.0))) > 0.01 or abs(float(vel.get("angular_radps", 0.0))) > 0.02:
                            moving_seen = True
                            break

                self.assertIsNotNone(animal_telem)
                assert animal_telem is not None
                self.assertEqual(animal_telem["mode"], MODE_ANIMAL)
                self.assertEqual(animal_telem["mode_name"], "ANIMAL")
                self.assertTrue(moving_seen)

        html = (DASHBOARD_DIR / "static" / "index.html").read_text(encoding="utf-8")
        self.assertIn('data-mode="7"', html)

    def test_14_multiclient_zero_drive_preserves_autonav(self) -> None:
        sys.path.insert(0, str(DASHBOARD_DIR))
        import server
        from rover2wd_bridge.protocol_codec import MODE_ANIMAL, MODE_MANUAL, MODE_ROS2_NAV

        st = server.SharedDashboardState(runtime_mode="udp_live", rover_ip="127.0.0.1")
        rt = server.StandaloneUdpRuntime(st, rover_ip="127.0.0.1", enable_sim=False, enable_serial=False, auto_serial=False)
        try:
            ok, _ = rt.handle_command("nav_goal", {"x": 1.2, "y": 0.4})
            self.assertTrue(ok)
            self.assertEqual(rt._desired_mode, MODE_ROS2_NAV)
            self.assertTrue(rt.goal_ctrl.active)

            # Second client (e.g., mobile joystick cancel or browser blur) sends zero manual_drive:
            # MUST NOT cancel Auto-Nav goal or switch mode to MANUAL.
            ok, detail = rt.handle_command("manual_drive", {"throttle_permille": 0, "steer_permille": 0})
            self.assertTrue(ok)
            self.assertIn("Ignored", detail)
            self.assertEqual(rt._desired_mode, MODE_ROS2_NAV)
            self.assertTrue(rt.goal_ctrl.active)

            # Same protection in Animal mode:
            ok, _ = rt.handle_command("set_mode", {"mode": MODE_ANIMAL})
            self.assertTrue(ok)
            ok, _ = rt.handle_command("manual_drive", {"throttle_permille": 0, "steer_permille": 0})
            self.assertTrue(ok)
            self.assertEqual(rt._desired_mode, MODE_ANIMAL)

            # Intentional non-zero manual drive MUST take over into MANUAL:
            ok, _ = rt.handle_command("manual_drive", {"throttle_permille": 450, "steer_permille": 0})
            self.assertTrue(ok)
            self.assertEqual(rt._desired_mode, MODE_MANUAL)
        finally:
            rt.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
