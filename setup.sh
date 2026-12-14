#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

echo "============================================================"
echo "  Kavach Miniature Train - First-Time Setup (Linux/macOS)"
echo "============================================================"

PYTHON_BIN="${PYTHON_BIN:-python3}"
if ! command -v "$PYTHON_BIN" >/dev/null 2>&1; then
  echo "[ERROR] python3 not found. Please install Python 3.10+ and retry."
  exit 1
fi

if [ ! -x ".venv/bin/python" ]; then
  echo "[1/4] Creating virtual environment in .venv ..."
  "$PYTHON_BIN" -m venv .venv
else
  echo "[1/4] Using existing .venv ..."
fi

echo "[2/4] Installing Python dependencies ..."
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r requirements.txt

echo "[3/4] Checking PlatformIO CLI (optional, for flashing ESP32s) ..."
if command -v pio >/dev/null 2>&1 || [ -x "$HOME/.platformio/penv/bin/pio" ]; then
  echo "      PlatformIO CLI detected."
else
  echo "      [INFO] PlatformIO not found. Install PlatformIO Core or VS Code extension to flash ESP32 firmware."
fi

echo "[4/4] Running offline self-check ..."
.venv/bin/python kavach_manager.py --check

echo ""
echo "Setup complete! Run ./start_dashboard.sh or:"
echo "  .venv/bin/python kavach_manager.py --dashboard"
