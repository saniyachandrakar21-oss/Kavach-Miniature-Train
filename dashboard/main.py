"""Kavach Miniature Train — Hardware-Only Localhost Monitor.

- Zero simulation mode: connects directly to ESP32 #3 USB Gateway (115200 baud).
- Automatic USB port scanning & connection controlled by the UI Auto-Connect switch.
- Tracks Gateway USB link, Train 1 (A) link, Train 2 (B) link, and Train 1 <-> Train 2 peer link.
- Maintains separate event logs per train and computes Same-Track vs. Different-Track safety status.
"""

from __future__ import annotations

import asyncio
import csv
import json
import logging
import os
import threading
import time
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from datetime import datetime
from pathlib import Path
from typing import Any

import serial
import serial.tools.list_ports
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

logger = logging.getLogger("kavach")

BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / "static"
LOGS_DIR = BASE_DIR / "logs"
LOGS_DIR.mkdir(exist_ok=True)

BRAKE_LABELS = {
    0: "CLEAR",
    1: "POSITION GAP BRAKE",
    2: "ULTRASONIC REFLEX",
    3: "MANUAL E-STOP",
    4: "PEER WATCHDOG",
}

USB_UART_HINTS = ("CP210", "CH340", "CH341", "CH910", "FTDI", "USB", "SILABS", "UART", "ESPRESSIF")
SENSOR_BITS = (
    ("mpu6050", 0),
    ("as5600", 1),
    ("rc522", 2),
    ("hcsr04p", 3),
    ("gps", 4),
    ("oled", 5),
    ("gw_link", 6),
    ("peer_link", 7),
)


class CommandRequest(BaseModel):
    cmd: str
    val: int | None = None
    train_id: int | None = None
    track_id: int | None = None
    dir: int | None = None


class AutoConnectRequest(BaseModel):
    enabled: bool


def track_name(tid: int) -> str:
    """Return human-readable track label."""
    return "TRACK A" if tid == 1 else "TRACK B"


def decode_sensor_health(mask: int) -> tuple[dict[str, bool], bool]:
    """Decode sensor_health bitmask and return (flags_dict, core_healthy)."""
    sensors = {name: bool(mask & (1 << bit)) for name, bit in SENSOR_BITS}
    core_healthy = (
        sensors["mpu6050"]
        and sensors["as5600"]
        and sensors["rc522"]
        and sensors["hcsr04p"]
    )
    return sensors, core_healthy


def compute_track_status(t1: dict[str, Any], t2: dict[str, Any]) -> dict[str, Any]:
    """Compute Same-Track vs Different-Track collision status and separation distance."""
    both_online = bool(t1["online"] and t2["online"])
    if not both_online:
        s1 = f"ONLINE ({t1['track_name']})" if t1["online"] else "OFFLINE"
        s2 = f"ONLINE ({t2['track_name']})" if t2["online"] else "OFFLINE"
        return {
            "code": "WAITING",
            "headline": "WAITING FOR BOTH TRAINS",
            "detail": f"Train 1: {s1}  |  Train 2: {s2}",
            "same_track": False,
            "distance_cm": None,
        }

    if t1["track_id"] != t2["track_id"]:
        return {
            "code": "SAFE_DIFF",
            "headline": "ON DIFFERENT TRACKS — SAFE",
            "detail": f"Train 1 on {t1['track_name']}  |  Train 2 on {t2['track_name']}",
            "same_track": False,
            "distance_cm": None,
        }

    raw_diff = abs(float(t1["pos_cm"]) - float(t2["pos_cm"]))
    dist_cm = min(raw_diff, 300.0 - raw_diff)
    same_dir = int(t1["dir"]) == int(t2["dir"])
    mode_txt = "SAME DIRECTION" if same_dir else "OPPOSITE DIRECTION (HEAD-ON)"
    braking = (t1["brake_reason"] != 0) or (t2["brake_reason"] != 0)
    trig = max(float(t1["d_trigger_cm"]), float(t2["d_trigger_cm"]))

    return {
        "code": "DANGER_SAME" if braking else "WARN_SAME",
        "headline": f"ON SAME TRACK ({t1['track_name']}) — DISTANCE: {dist_cm:.1f} cm",
        "detail": f"Approach: {mode_txt}  |  Trigger: {trig:.1f} cm",
        "same_track": True,
        "distance_cm": round(dist_cm, 1),
    }


class KavachHardwareState:
    """Thread-safe container for hardware telemetry, logs, and serial link."""

    def __init__(self) -> None:
        self.auto_connect: bool = True
        self.serial_port: str | None = None
        self.serial_baud: int = 115200
        self.gateway_usb_connected: bool = False
        self.gateway_hb_ms: int = 0
        self.gateway_mac: str = "—"
        self.gateway_tx_ok: int = 0
        self.gateway_tx_fail: int = 0
        self.serial_status_msg: str = "Scanning USB ports..."

        self.estop_latched: bool = False
        self.throttle_pct: int = 55
        self.rx_packets: int = 0
        self.rx_errors: int = 0

        self.trains: dict[str, dict[str, Any]] = {
            "1": self._empty_train(1),
            "2": self._empty_train(2),
        }
        self.logs_t1: list[dict[str, str]] = []
        self.logs_t2: list[dict[str, str]] = []
        self.ws_clients: set[WebSocket] = set()

        self._ser: serial.Serial | None = None
        self._ser_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._stop_event = threading.Event()
        self.log_file_path: Path | None = None
        self._csv_fp: Any = None
        self._csv_writer: Any = None
        self._init_csv_logger()

    @staticmethod
    def _empty_train(train_id: int) -> dict[str, Any]:
        return {
            "train_id": train_id,
            "seq": 0,
            "uptime_ms": 0,
            "ftsp_offset_us": 0,
            "track_id": 1,
            "track_name": "TRACK A",
            "dir": 1,
            "rfid_tag": 0,
            "pos_cm": 0.0,
            "pos_std_cm": 0.0,
            "speed_cms": 0.0,
            "yaw_dps": 0.0,
            "servo_deg": 90.0,
            "us_cm": -1.0,
            "us_gated": 0,
            "gap_safe_cm": 999.0,
            "d_trigger_cm": 14.0,
            "brake_reason": 0,
            "brake_label": "CLEAR",
            "gps_fix": 0,
            "as5600_agc": 0,
            "sensor_health": 0,
            "sensors": {name: False for name, _ in SENSOR_BITS},
            "healthy": False,
            "last_rx_ms": 0,
            "online": False,
        }

    def _init_csv_logger(self) -> None:
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")  # noqa: DTZ005 (local time on purpose)
        self.log_file_path = LOGS_DIR / f"kavach_hw_{ts}.csv"
        self._csv_fp = open(self.log_file_path, "w", newline="", encoding="utf-8")  # noqa: SIM115
        self._csv_writer = csv.writer(self._csv_fp)
        self._csv_writer.writerow([
            "host_ts", "train_id", "uptime_ms", "track_id", "dir", "rfid_tag",
            "pos_cm", "speed_cms", "yaw_dps", "servo_deg", "us_cm",
            "gap_safe_cm", "d_trigger_cm", "brake_reason", "as5600_agc", "sensor_health",
        ])

    def _push_log(self, tid: str, level: str, msg: str) -> None:
        entry = {"ts": datetime.now().strftime("%H:%M:%S"), "level": level, "msg": msg}  # noqa: DTZ005
        target = self.logs_t1 if tid == "1" else self.logs_t2
        target.insert(0, entry)
        if len(target) > 40:
            target.pop()

    def _record_train_events(
        self, tid: str, t: dict[str, Any], prev: tuple[bool, int, int, int, int]
    ) -> None:
        prev_online, prev_brake, prev_track, prev_uptime, prev_rfid = prev
        up = int(t["uptime_ms"])
        br = int(t["brake_reason"])
        trk = int(t["track_id"])
        rfid = int(t["rfid_tag"])

        if not prev_online:
            status = "HEALTHY" if t["healthy"] else "CHECK"
            self._push_log(tid, "OK", f"Connected on {t['track_name']} (Sensors: {status})")
        if prev_uptime > 2000 and up < prev_uptime:
            self._push_log(tid, "CRIT", "ESP32 REBOOTED (Check 5V buck / motor capacitor!)")
        if trk != prev_track:
            self._push_log(tid, "INFO", f"Switched to {t['track_name']}")
        if rfid != prev_rfid and rfid > 0:
            self._push_log(tid, "INFO", f"RFID Sleeper #{rfid} @ {float(t['pos_cm']):.1f} cm")
        if br != prev_brake:
            lvl = "CRIT" if br != 0 else "OK"
            self._push_log(tid, lvl, f"Brake -> {t['brake_label']} (US={t['us_cm']}cm, Gap={t['gap_safe_cm']}cm)")

    def _write_csv_row(self, tid: str, t: dict[str, Any], mask: int) -> None:
        if not self._csv_writer:
            return
        self._csv_writer.writerow([
            datetime.now().isoformat(timespec="milliseconds"),  # noqa: DTZ005
            tid, t["uptime_ms"], t["track_id"], t.get("dir", 1), t.get("rfid_tag", 0),
            t.get("pos_cm", 0), t.get("speed_cms", 0), t.get("yaw_dps", 0),
            t.get("servo_deg", 90), t.get("us_cm", -1), t.get("gap_safe_cm", 999),
            t.get("d_trigger_cm", 14), t["brake_reason"], t.get("as5600_agc", 0), mask,
        ])
        if self.rx_packets % 20 == 0 and self._csv_fp:
            self._csv_fp.flush()

    def _ingest_telemetry(self, data: dict[str, Any], now_ms: int) -> None:
        tid = str(data.get("train_id", ""))
        if tid not in self.trains:
            return

        mask = int(data.get("sensor_health", 0))
        sensors, core_healthy = decode_sensor_health(mask)
        br = int(data.get("brake_reason", 0))
        trk = int(data.get("track_id", 1))

        with self._state_lock:
            t = self.trains[tid]
            prev = (t["online"], t["brake_reason"], t["track_id"], t["uptime_ms"], t["rfid_tag"])
            t.update(data)
            t["track_name"] = track_name(trk)
            t["brake_label"] = BRAKE_LABELS.get(br, f"CODE {br}")
            t["sensors"] = sensors
            t["healthy"] = core_healthy
            t["last_rx_ms"] = now_ms
            t["online"] = True
            self.rx_packets += 1
            self._record_train_events(tid, t, prev)
            self._write_csv_row(tid, t, mask)

    def ingest_json_line(self, raw: str) -> None:
        """Parse and dispatch a single JSON line from the ESP32 Gateway."""
        try:
            data = json.loads(raw)
        except json.JSONDecodeError:
            self.rx_errors += 1
            return

        mtype = data.get("type", "")
        now_ms = int(time.time() * 1000)

        if mtype == "telemetry":
            self._ingest_telemetry(data, now_ms)
        elif mtype == "gateway_hb":
            self.gateway_hb_ms = now_ms
            self.gateway_mac = data.get("mac", self.gateway_mac)
            self.gateway_tx_ok = int(data.get("tx_ok", 0))
            self.gateway_tx_fail = int(data.get("tx_fail", 0))
        elif mtype == "gateway_ready":
            self.gateway_hb_ms = now_ms
            self.gateway_mac = data.get("mac", "—")
            with self._state_lock:
                ch = data.get("channel", "?")
                self._push_log("1", "INFO", f"Gateway ready ({self.gateway_mac}) Ch {ch}")
                self._push_log("2", "INFO", f"Gateway ready ({self.gateway_mac}) Ch {ch}")
        elif mtype == "ack":
            cmd = data.get("cmd", "")
            with self._state_lock:
                self._push_log("1", "INFO", f"GW ACK: {cmd}")
                self._push_log("2", "INFO", f"GW ACK: {cmd}")

    def send_command(self, payload: dict[str, Any]) -> dict[str, Any]:
        """Forward UI command JSON over USB Serial to the Gateway ESP32."""
        cmd = str(payload.get("cmd", "")).upper()
        with self._state_lock:
            if cmd == "ESTOP":
                self.estop_latched = True
                self._push_log("1", "CRIT", "Operator sent EMERGENCY STOP")
                self._push_log("2", "CRIT", "Operator sent EMERGENCY STOP")
            elif cmd == "RELEASE":
                self.estop_latched = False
                self._push_log("1", "OK", "Operator cleared EMERGENCY STOP")
                self._push_log("2", "OK", "Operator cleared EMERGENCY STOP")
            elif cmd == "THROTTLE" and payload.get("val") is not None:
                self.throttle_pct = max(0, min(100, int(payload["val"])))

        with self._ser_lock:
            if self._ser and self._ser.is_open:
                self._ser.write((json.dumps(payload) + "\n").encode("utf-8"))
                return {"ok": True, "sent": payload}
            return {"ok": False, "error": "Gateway USB not connected"}

    def disconnect_serial(self) -> None:
        """Close the active Gateway USB serial connection."""
        with self._ser_lock:
            if self._ser:
                try:
                    self._ser.close()
                except (serial.SerialException, OSError) as exc:
                    logger.debug("Serial close notice: %s", exc)
                self._ser = None
        self.gateway_usb_connected = False
        self.serial_port = None

    def snapshot(self) -> dict[str, Any]:
        """Return a thread-safe point-in-time snapshot for WebSocket and REST clients."""
        now_ms = int(time.time() * 1000)
        with self._state_lock:
            for tid in ("1", "2"):
                t = self.trains[tid]
                was_online = t["online"]
                t["online"] = (t["last_rx_ms"] > 0) and ((now_ms - t["last_rx_ms"]) < 1200)
                if was_online and not t["online"]:
                    self._push_log(tid, "CRIT", "Radio link lost (>1.2s)")

            t1 = dict(self.trains["1"])
            t2 = dict(self.trains["2"])
            logs_1 = list(self.logs_t1[:20])
            logs_2 = list(self.logs_t2[:20])

        gw_alive = self.gateway_usb_connected and ((now_ms - self.gateway_hb_ms) < 2500)
        both_online = bool(t1["online"] and t2["online"])
        peer_link_ok = both_online and (t1["sensors"]["peer_link"] or t2["sensors"]["peer_link"])

        return {
            "auto_connect": self.auto_connect,
            "serial_port": self.serial_port,
            "serial_status_msg": self.serial_status_msg,
            "gateway_usb_connected": self.gateway_usb_connected,
            "gateway_alive": gw_alive,
            "gateway_mac": self.gateway_mac,
            "gateway_tx_ok": self.gateway_tx_ok,
            "gateway_tx_fail": self.gateway_tx_fail,
            "peer_link_ok": peer_link_ok,
            "all_connected": gw_alive and both_online and peer_link_ok,
            "estop_latched": self.estop_latched,
            "throttle_pct": self.throttle_pct,
            "rx_packets": self.rx_packets,
            "track_status": compute_track_status(t1, t2),
            "trains": {"1": t1, "2": t2},
            "logs_t1": logs_1,
            "logs_t2": logs_2,
        }


state = KavachHardwareState()


def pick_esp32_port() -> str | None:
    """Return the first connected ESP32 USB-UART COM port, skipping Bluetooth ports."""
    for p in serial.tools.list_ports.comports():
        desc = f"{p.description or ''} {p.hwid or ''}".upper()
        if "BTHENUM" in desc or "BLUETOOTH" in desc:
            continue
        if any(h in desc for h in USB_UART_HINTS):
            return p.device
    return None


def _open_gateway_serial(port: str, baud: int) -> serial.Serial:
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 0.25
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def _stream_serial_lines(ser: serial.Serial) -> None:
    while not state._stop_event.is_set() and state.auto_connect:
        if not ser.is_open:
            break
        raw = ser.readline().decode("utf-8", errors="ignore").strip()
        if raw.startswith("{") and raw.endswith("}"):
            state.ingest_json_line(raw)


def auto_serial_worker() -> None:
    """Automatically scans and connects to the ESP32 Gateway whenever auto_connect is ON."""
    while not state._stop_event.is_set():
        if not state.auto_connect:
            if state.gateway_usb_connected:
                state.disconnect_serial()
                state.serial_status_msg = "Auto-connect OFF"
            time.sleep(0.3)
            continue

        port = pick_esp32_port()
        if not port:
            state.gateway_usb_connected = False
            state.serial_port = None
            state.serial_status_msg = "No ESP32 USB Gateway detected — plug in Gateway ESP32"
            time.sleep(1.5)
            continue

        try:
            state.serial_status_msg = f"Connecting to {port}..."
            ser = _open_gateway_serial(port, state.serial_baud)
            with state._ser_lock:
                state._ser = ser
            state.serial_port = port
            state.gateway_usb_connected = True
            state.serial_status_msg = f"Connected on {port} @ {state.serial_baud}"
            _stream_serial_lines(ser)
        except (serial.SerialException, OSError, ValueError) as exc:
            state.serial_status_msg = f"Port {port} lost ({exc}) — retrying..."
            state.disconnect_serial()
            time.sleep(1.5)


async def ws_broadcaster() -> None:
    while True:
        if state.ws_clients:
            payload = json.dumps(state.snapshot())
            dead = []
            for ws in list(state.ws_clients):
                try:
                    await ws.send_text(payload)
                except (WebSocketDisconnect, RuntimeError, OSError):
                    dead.append(ws)
            for ws in dead:
                state.ws_clients.discard(ws)
        await asyncio.sleep(0.05)


@asynccontextmanager
async def lifespan(_app: FastAPI) -> AsyncIterator[None]:
    threading.Thread(target=auto_serial_worker, daemon=True).start()
    task = asyncio.create_task(ws_broadcaster())
    yield
    task.cancel()
    state._stop_event.set()
    state.disconnect_serial()
    if state._csv_fp and not state._csv_fp.closed:
        state._csv_fp.close()
    state._csv_fp = None


app = FastAPI(title="Kavach Hardware Monitor", lifespan=lifespan)
app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(STATIC_DIR / "index.html")


@app.get("/api/state")
async def api_state() -> JSONResponse:
    return JSONResponse(state.snapshot())


@app.post("/api/autoconnect")
async def api_autoconnect(req: AutoConnectRequest) -> JSONResponse:
    state.auto_connect = req.enabled
    if not req.enabled:
        state.disconnect_serial()
    return JSONResponse({"ok": True, "auto_connect": state.auto_connect})


@app.post("/api/command")
async def api_command(req: CommandRequest) -> JSONResponse:
    payload = {k: v for k, v in req.model_dump().items() if v is not None}
    return JSONResponse(state.send_command(payload))


@app.get("/api/logs/latest")
async def api_download_log() -> FileResponse:
    if state._csv_fp and not state._csv_fp.closed:
        state._csv_fp.flush()
    filename = state.log_file_path.name if state.log_file_path else "kavach_hw.csv"
    return FileResponse(path=state.log_file_path, filename=filename, media_type="text/csv")


@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket) -> None:
    await ws.accept()
    state.ws_clients.add(ws)
    try:
        while True:
            text = await ws.receive_text()
            try:
                msg = json.loads(text)
                if "cmd" in msg:
                    state.send_command(msg)
            except json.JSONDecodeError:
                pass
    except WebSocketDisconnect:
        state.ws_clients.discard(ws)


if __name__ == "__main__":
    host = os.environ.get("KAVACH_HOST", "127.0.0.1")
    port = int(os.environ.get("KAVACH_PORT", "8000"))
    uvicorn.run(app, host=host, port=port)
