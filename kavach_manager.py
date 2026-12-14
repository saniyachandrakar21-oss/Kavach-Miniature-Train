"""Kavach Automation & Hardware Manager.

Unified cross-platform automation tool for the Kavach Miniature Train project:
- Auto-detects connected ESP32 USB-UART COM/tty ports (skipping Bluetooth ports).
- One-click build & upload for bench_diag, gateway, train_a, and train_b via PlatformIO.
- Automated dashboard launcher + browser auto-open.
- Self-check runner (`--check`) to verify Python modules and test suite without hardware.
- Launches Serial Studio and VS Code firmware workspace when installed.
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import threading
import time
import unittest
import webbrowser
from collections.abc import Callable
from pathlib import Path

import serial.tools.list_ports

BASE_DIR = Path(__file__).resolve().parent
FIRMWARE_DIR = BASE_DIR / "firmware"
DASHBOARD_DIR = BASE_DIR / "dashboard"
TESTS_DIR = BASE_DIR / "tests"

ENV_DESCRIPTIONS: dict[str, str] = {
    "bench_diag": "Day-1 Breadboard Sensor Smoke Test (MPU-6050, AS5600, RC522, HC-SR04P)",
    "gateway": "ESP32 #3 USB Gateway Node (50 ms FTSP Beacon + 500 ms Heartbeat)",
    "train_a": "Train 1 (Train A) Node (Slot 1: Soft-start + position filter + Short-Brake)",
    "train_b": "Train 2 (Train B) Node (Slot 2: Soft-start + position filter + Short-Brake)",
}

UART_KEYWORDS = ("CP210", "CH340", "CH341", "CH910", "FTDI", "SILABS", "USB", "UART", "ESPRESSIF")


def _first_existing(candidates: list[Path]) -> Path | None:
    """Return the first existing file path from a candidate list."""
    for path in candidates:
        if path.is_file():
            return path
    return None


def get_python_cmd() -> str:
    """Prefer the project .venv Python if present, otherwise use the active interpreter."""
    venv_candidates = [
        BASE_DIR / ".venv" / "Scripts" / "python.exe",
        BASE_DIR / ".venv" / "bin" / "python",
    ]
    found = _first_existing(venv_candidates)
    return str(found) if found else sys.executable


def get_pio_cmd() -> str:
    """Resolve PlatformIO Core executable cross-platform."""
    on_path = shutil.which("pio") or shutil.which("platformio")
    if on_path:
        return on_path
    pio_candidates = [
        Path.home() / ".platformio" / "penv" / "Scripts" / "pio.exe",
        Path.home() / ".platformio" / "penv" / "bin" / "pio",
    ]
    found = _first_existing(pio_candidates)
    return str(found) if found else "pio"


def find_serial_studio() -> str | None:
    """Locate Serial Studio via environment override, PATH, or standard OS install folders."""
    env_override = os.environ.get("SERIAL_STUDIO_PATH", "").strip()
    if env_override and Path(env_override).is_file():
        return env_override

    for exe_name in ("Serial-Studio-Pro", "Serial-Studio", "serial-studio"):
        on_path = shutil.which(exe_name)
        if on_path:
            return on_path

    candidates: list[Path] = []
    for env_var in ("ProgramFiles", "ProgramFiles(x86)", "LOCALAPPDATA"):
        base = os.environ.get(env_var, "").strip()
        if base:
            candidates.append(Path(base) / "Serial Studio Pro" / "bin" / "Serial-Studio-Pro.exe")
            candidates.append(Path(base) / "Serial Studio" / "bin" / "Serial-Studio.exe")
    candidates.extend([
        Path("/Applications/Serial Studio.app/Contents/MacOS/Serial Studio"),
        Path("/usr/bin/serial-studio"),
        Path("/usr/local/bin/serial-studio"),
    ])
    found = _first_existing(candidates)
    return str(found) if found else None


def find_vscode() -> str | None:
    """Locate VS Code CLI cross-platform."""
    on_path = shutil.which("code")
    if on_path:
        return on_path
    local_app = os.environ.get("LOCALAPPDATA", "").strip()
    if local_app:
        candidate = Path(local_app) / "Programs" / "Microsoft VS Code" / "Code.exe"
        if candidate.is_file():
            return str(candidate)
    return None


def is_esp32_device(port_info: str) -> bool:
    """Check if device description/HWID matches an ESP32 USB-UART bridge."""
    upper = port_info.upper()
    if "BTHENUM" in upper or "BLUETOOTH" in upper:
        return False
    return any(keyword in upper for keyword in UART_KEYWORDS)


def list_com_ports() -> list[dict[str, str | bool]]:
    """Scan and return all available serial ports with description and ESP32 detection."""
    ports: list[dict[str, str | bool]] = []
    for port in serial.tools.list_ports.comports():
        info = f"{port.description or ''} {port.hwid or ''}"
        ports.append({
            "device": port.device,
            "description": port.description or "Unknown Device",
            "is_esp32": is_esp32_device(info),
        })
    return ports


def get_default_port() -> str | None:
    """Auto-detect the first connected ESP32 serial port if available."""
    for p in list_com_ports():
        if p["is_esp32"]:
            return str(p["device"])
    return None


def print_ports_table() -> None:
    """Print connected serial devices in a clean table format."""
    ports = list_com_ports()
    print("\n--- Connected Serial Ports ---")
    if not ports:
        print("  [!] No serial ports detected. Plug in your ESP32 board.")
        return
    for p in ports:
        marker = "[ESP32 / UART]" if p["is_esp32"] else "[Other]"
        print(f"  * {p['device']:<12} : {p['description']} {marker}")
    print("------------------------------")


def flash_firmware(env_name: str, port: str | None = None) -> bool:
    """Build and upload specified firmware environment to target ESP32."""
    if env_name not in ENV_DESCRIPTIONS:
        print(f"[ERROR] Unknown environment '{env_name}'. Choose from: {list(ENV_DESCRIPTIONS)}")
        return False

    cmd = [get_pio_cmd(), "run", "-d", str(FIRMWARE_DIR), "-e", env_name, "-t", "upload"]
    target_port = port or get_default_port()
    if target_port:
        cmd.extend(["--upload-port", target_port])
        print(f"\n>>> Flashing '{env_name}' to {target_port} ({ENV_DESCRIPTIONS[env_name]})...")
    else:
        print(f"\n>>> Flashing '{env_name}' (Auto-detecting port)...")

    result = subprocess.run(cmd, check=False)
    if result.returncode == 0:
        print(f"\n[SUCCESS] '{env_name}' uploaded successfully!")
        return True
    print(f"\n[FAILED] Upload of '{env_name}' failed with code {result.returncode}.")
    return False


def _delayed_open_browser(url: str) -> None:
    time.sleep(1.5)
    webbrowser.open(url)


def launch_dashboard(host: str = "127.0.0.1", port: int = 8000, no_browser: bool = False) -> None:
    """Launch the Kavach Hardware Monitor and open browser automatically."""
    url = f"http://{host}:{port}"
    print(f"\n>>> Starting Kavach Hardware Monitor ({url})...")
    cmd = [get_python_cmd(), "-m", "uvicorn", "main:app", "--host", host, "--port", str(port)]
    if not no_browser:
        threading.Thread(target=_delayed_open_browser, args=(url,), daemon=True).start()
    subprocess.run(cmd, check=False, cwd=str(DASHBOARD_DIR))


def launch_serial_studio() -> None:
    """Launch Serial Studio if installed on the system."""
    exe = find_serial_studio()
    if exe:
        print(f"\n>>> Launching Serial Studio from {exe}...")
        subprocess.Popen([exe])
    else:
        print("[!] Serial Studio not found on PATH. Set SERIAL_STUDIO_PATH to its executable if installed.")


def launch_vscode() -> None:
    """Open VS Code pre-focused on the firmware folder."""
    target = find_vscode()
    if not target:
        print("[!] VS Code CLI ('code') not found on PATH.")
        return
    print(f"\n>>> Opening VS Code for firmware folder: {FIRMWARE_DIR}...")
    subprocess.Popen([target, str(FIRMWARE_DIR)])


def run_self_check() -> int:
    """Run automated unit tests to verify installation without requiring physical ESP32 hardware."""
    if not TESTS_DIR.is_dir():
        print(f"[ERROR] Tests directory not found: {TESTS_DIR}")
        return 1
    suite = unittest.defaultTestLoader.discover(start_dir=str(TESTS_DIR), pattern="test_*.py")
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    return 0 if result.wasSuccessful() else 1


def build_menu_actions() -> dict[str, tuple[str, Callable[[], None]]]:
    """Map menu keys to human-readable labels and callback functions."""
    return {
        "1": ("Flash 'bench_diag' (Day-1 Sensor & Breadboard Smoke Test)", lambda: flash_firmware("bench_diag")),
        "2": ("Flash 'gateway'    (ESP32 #3 USB Gateway Node)", lambda: flash_firmware("gateway")),
        "3": ("Flash 'train_a'    (ESP32 #1 Train 1 / A)", lambda: flash_firmware("train_a")),
        "4": ("Flash 'train_b'    (ESP32 #2 Train 2 / B)", lambda: flash_firmware("train_b")),
        "5": ("Launch Automated Dashboard (http://127.0.0.1:8000)", launch_dashboard),
        "6": ("Open Serial Studio         (Bench Real-time Plotting)", launch_serial_studio),
        "7": ("Open VS Code               (Firmware Workspace)", launch_vscode),
        "8": ("Scan Serial / COM Ports", print_ports_table),
        "9": ("Run Software Self-Check    (Offline Verification Suite)", lambda: run_self_check()),
    }


def execute_menu_choice(choice: str, actions: dict[str, tuple[str, Callable[[], None]]]) -> bool:
    """Execute the selected menu action. Returns False if user selected exit."""
    if choice == "0":
        print("Goodbye!")
        return False
    action = actions.get(choice)
    if action:
        action[1]()
    else:
        print("[!] Invalid choice. Please enter 0-9.")
    return True


def interactive_menu() -> None:
    """Interactive console menu for complete Kavach workflow automation."""
    actions = build_menu_actions()
    while True:
        print("\n" + "=" * 62)
        print("     KAVACH MINIATURE TRAIN - AUTOMATION & HARDWARE CENTER")
        print("=" * 62)
        for key, (label, _) in actions.items():
            print(f" {key}. {label}")
        print(" 0. Exit")
        print("=" * 62)

        try:
            choice = input("Enter choice (0-9): ").strip()
        except (KeyboardInterrupt, EOFError):
            print("\nExiting.")
            break

        if not execute_menu_choice(choice, actions):
            break


def main() -> None:
    """CLI argument parser and entry point."""
    parser = argparse.ArgumentParser(description="Kavach Miniature Train Automation Tool")
    parser.add_argument("--flash", choices=list(ENV_DESCRIPTIONS), help="Build and upload an environment")
    parser.add_argument("--port", help="Target serial port for upload (e.g., COM5 or /dev/ttyUSB0)")
    parser.add_argument("--dashboard", action="store_true", help="Launch live hardware dashboard")
    parser.add_argument("--host", default="127.0.0.1", help="Dashboard bind host (default: 127.0.0.1)")
    parser.add_argument("--web-port", type=int, default=8000, help="Dashboard HTTP port (default: 8000)")
    parser.add_argument("--no-browser", action="store_true", help="Do not auto-open browser on --dashboard")
    parser.add_argument("--serial-studio", action="store_true", help="Launch Serial Studio")
    parser.add_argument("--vscode", action="store_true", help="Open VS Code in firmware directory")
    parser.add_argument("--ports", action="store_true", help="List connected serial ports")
    parser.add_argument("--check", action="store_true", help="Run offline software verification tests")

    args = parser.parse_args()
    if args.check:
        sys.exit(run_self_check())

    handlers: list[tuple[bool, Callable[[], None]]] = [
        (bool(args.ports), print_ports_table),
        (bool(args.flash), lambda: flash_firmware(args.flash, port=args.port)),
        (bool(args.dashboard), lambda: launch_dashboard(host=args.host, port=args.web_port, no_browser=args.no_browser)),
        (bool(args.serial_studio), launch_serial_studio),
        (bool(args.vscode), launch_vscode),
    ]

    for condition, handler in handlers:
        if condition:
            handler()
            return

    interactive_menu()


if __name__ == "__main__":
    main()
