@echo off
setlocal
cd /d "%~dp0"
echo Starting Kavach Miniature Train Hardware Dashboard...
if exist ".venv\Scripts\python.exe" (
    ".venv\Scripts\python.exe" kavach_manager.py --dashboard
) else (
    python kavach_manager.py --dashboard
)
pause
endlocal
