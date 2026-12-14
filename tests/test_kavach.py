"""Offline verification suite for Kavach Miniature Train dashboard and manager."""

from __future__ import annotations

import importlib.util
import json
import sys
import time
import unittest
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
DASHBOARD_DIR = REPO_ROOT / "dashboard"

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
if str(DASHBOARD_DIR) not in sys.path:
    sys.path.insert(0, str(DASHBOARD_DIR))

import main as dashboard_main

import kavach_manager

HAS_HTTPX = importlib.util.find_spec("httpx") is not None


class TestDashboardLogic(unittest.TestCase):
    """Unit tests for sensor decoding, track collision math, and telemetry ingestion."""

    def setUp(self) -> None:
        self.hw = dashboard_main.KavachHardwareState()
        self._created_log = self.hw.log_file_path

    def tearDown(self) -> None:
        if self.hw._csv_fp:
            self.hw._csv_fp.close()
        if self._created_log and self._created_log.exists():
            self._created_log.unlink(missing_ok=True)

    def test_decode_sensor_health(self) -> None:
        """Core health requires MPU6050, AS5600, RC522, and HC-SR04P bits (0..3)."""
        flags_ok, core_ok = dashboard_main.decode_sensor_health(0b00001111)
        self.assertTrue(core_ok)
        self.assertTrue(flags_ok["mpu6050"])
        self.assertTrue(flags_ok["hcsr04p"])
        self.assertFalse(flags_ok["gps"])

        _, core_missing = dashboard_main.decode_sensor_health(0b00000111)
        self.assertFalse(core_missing)

    def test_track_status_waiting_and_parallel(self) -> None:
        """Offline trains wait; different tracks report SAFE_DIFF."""
        t1 = self.hw._empty_train(1)
        t2 = self.hw._empty_train(2)
        self.assertEqual(dashboard_main.compute_track_status(t1, t2)["code"], "WAITING")

        t1.update({"online": True, "track_id": 1, "track_name": "TRACK A"})
        t2.update({"online": True, "track_id": 2, "track_name": "TRACK B"})
        res = dashboard_main.compute_track_status(t1, t2)
        self.assertEqual(res["code"], "SAFE_DIFF")
        self.assertFalse(res["same_track"])

    def test_track_status_same_track_wrap_and_headon(self) -> None:
        """Same-track separation wraps around the 300 cm loop and detects head-on braking."""
        t1 = self.hw._empty_train(1)
        t2 = self.hw._empty_train(2)
        t1.update({"online": True, "track_id": 1, "track_name": "TRACK A", "pos_cm": 10.0, "dir": 1})
        t2.update({"online": True, "track_id": 1, "track_name": "TRACK A", "pos_cm": 290.0, "dir": -1, "brake_reason": 1})
        res = dashboard_main.compute_track_status(t1, t2)
        self.assertTrue(res["same_track"])
        self.assertEqual(res["code"], "DANGER_SAME")
        self.assertAlmostEqual(res["distance_cm"], 20.0, places=1)
        self.assertIn("HEAD-ON", res["detail"])

    def test_ingest_json_line_and_reboot_detection(self) -> None:
        """Telemetry ingestion decodes packets, rejects invalid JSON, and flags reboots."""
        self.hw.ingest_json_line("{not-valid")
        self.assertEqual(self.hw.rx_errors, 1)

        self.hw.ingest_json_line(json.dumps({"type": "gateway_ready", "mac": "AA:BB:CC", "channel": 11}))
        self.assertEqual(self.hw.gateway_mac, "AA:BB:CC")

        pkt1 = {
            "type": "telemetry",
            "train_id": 1,
            "uptime_ms": 5000,
            "track_id": 1,
            "dir": 1,
            "rfid_tag": 3,
            "pos_cm": 120.5,
            "speed_cms": 32.0,
            "us_cm": 45.0,
            "gap_safe_cm": 90.0,
            "d_trigger_cm": 28.0,
            "brake_reason": 0,
            "sensor_health": 0xCF,
        }
        self.hw.ingest_json_line(json.dumps(pkt1))
        self.assertEqual(self.hw.rx_packets, 1)
        self.assertTrue(self.hw.trains["1"]["healthy"])

        pkt_reboot = dict(pkt1, uptime_ms=300, brake_reason=1)
        self.hw.ingest_json_line(json.dumps(pkt_reboot))
        self.assertTrue(any("REBOOTED" in entry["msg"] for entry in self.hw.logs_t1))


class TestManagerHelpers(unittest.TestCase):
    """Unit tests for kavach_manager CLI and serial port filters."""

    def test_is_esp32_device(self) -> None:
        """Accepts USB-UART chips and skips Bluetooth serial ports."""
        self.assertTrue(kavach_manager.is_esp32_device("Silicon Labs CP210x USB to UART Bridge (COM5)"))
        self.assertTrue(kavach_manager.is_esp32_device("USB-SERIAL CH340 (COM7)"))
        self.assertFalse(kavach_manager.is_esp32_device("Standard Serial over Bluetooth link BTHENUM\\..."))

    def test_menu_actions_and_commands(self) -> None:
        """Menu builder exposes expected keys and handles exit cleanly."""
        actions = kavach_manager.build_menu_actions()
        self.assertIn("5", actions)
        self.assertIn("9", actions)
        self.assertFalse(kavach_manager.execute_menu_choice("0", actions))
        self.assertTrue(bool(kavach_manager.get_python_cmd()))
        self.assertTrue(bool(kavach_manager.get_pio_cmd()))


@unittest.skipUnless(HAS_HTTPX, "httpx required for FastAPI TestClient")
class TestDashboardAPI(unittest.TestCase):
    """Integration checks for FastAPI routes and WebSocket endpoint."""

    def setUp(self) -> None:
        from fastapi.testclient import TestClient

        self._orig_auto = dashboard_main.state.auto_connect
        dashboard_main.state.auto_connect = False
        self.client = TestClient(dashboard_main.app)

    def tearDown(self) -> None:
        dashboard_main.state.auto_connect = self._orig_auto
        fp = dashboard_main.state._csv_fp
        if fp and not fp.closed:
            fp.flush()
            fp.close()
        dashboard_main.state._csv_fp = None
        log_path = dashboard_main.state.log_file_path
        if log_path and log_path.exists():
            log_path.unlink(missing_ok=True)

    def test_http_endpoints_and_websocket(self) -> None:
        """Verify index HTML, /api/state, /api/command, /api/logs/latest, and /ws."""
        with self.client as client:
            r_idx = client.get("/")
            self.assertEqual(r_idx.status_code, 200)
            self.assertIn("KAVACH Hardware Monitor", r_idx.text)

            r_state = client.get("/api/state")
            self.assertEqual(r_state.status_code, 200)
            body: dict[str, Any] = r_state.json()
            self.assertIn("track_status", body)
            self.assertIn("trains", body)

            r_auto = client.post("/api/autoconnect", json={"enabled": False})
            self.assertEqual(r_auto.status_code, 200)
            self.assertFalse(r_auto.json()["auto_connect"])

            r_cmd = client.post("/api/command", json={"cmd": "ESTOP"})
            self.assertEqual(r_cmd.status_code, 200)
            self.assertTrue(dashboard_main.state.estop_latched)
            client.post("/api/command", json={"cmd": "RELEASE"})
            self.assertFalse(dashboard_main.state.estop_latched)

            r_log = client.get("/api/logs/latest")
            self.assertEqual(r_log.status_code, 200)

            with client.websocket_connect("/ws") as ws:
                # ws_broadcaster pushes at 20 Hz (50 ms)
                time.sleep(0.1)
                msg = json.loads(ws.receive_text())
                self.assertIn("track_status", msg)


if __name__ == "__main__":
    unittest.main()
