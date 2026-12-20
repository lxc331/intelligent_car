@echo off
setlocal
cd /d "%~dp0"
title ClawPi Dashboard
where python.exe >nul 2>nul
if errorlevel 1 (
    py -3 -B tools\start_dashboard.py %*
) else (
    python -B tools\start_dashboard.py %*
)
if errorlevel 1 (
    pause
    exit /b 1
)
exit /b 0
