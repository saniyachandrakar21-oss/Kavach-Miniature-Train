@echo off
setlocal
cd /d "%~dp0"

echo ============================================================
echo   Kavach Miniature Train - First-Time Setup (Windows)
echo ============================================================

where python >nul 2>&1
if errorlevel 1 (
    echo [ERROR] Python 3.10+ not found on PATH. Install Python and retry.
    exit /b 1
)

if not exist ".venv\Scripts\python.exe" (
    echo [1/4] Creating virtual environment in .venv ...
    python -m venv .venv
    if errorlevel 1 exit /b 1
) else (
    echo [1/4] Using existing .venv ...
)

echo [2/4] Installing Python dependencies ...
".venv\Scripts\python.exe" -m pip install --upgrade pip
".venv\Scripts\python.exe" -m pip install -r requirements.txt
if errorlevel 1 exit /b 1

echo [3/4] Checking PlatformIO CLI (optional, for flashing ESP32s) ...
where pio >nul 2>&1
if errorlevel 1 (
    if exist "%USERPROFILE%\.platformio\penv\Scripts\pio.exe" (
        echo       Found PlatformIO at "%USERPROFILE%\.platformio\penv\Scripts\pio.exe"
    ) else (
        echo       [INFO] PlatformIO not found. Install VS Code + PlatformIO IDE extension to flash ESP32 firmware.
    )
) else (
    echo       PlatformIO CLI found on PATH.
)

echo [4/4] Running offline self-check ...
".venv\Scripts\python.exe" kavach_manager.py --check
if errorlevel 1 exit /b 1

echo.
echo Setup complete! Run start_dashboard.bat or:
echo   .venv\Scripts\python.exe kavach_manager.py --dashboard
endlocal
