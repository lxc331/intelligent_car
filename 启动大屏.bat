@echo off
setlocal
cd /d "%~dp0"
title ClawPi Dashboard
set PYTHONUNBUFFERED=1
set "PY312=%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
if exist "%PY312%" (
    "%PY312%" -u -B tools\start_dashboard.py %*
) else (
    where py >nul 2>nul
    if not errorlevel 1 (
        py -3 -u -B tools\start_dashboard.py %*
    ) else (
        python -u -B tools\start_dashboard.py %*
    )
)
if errorlevel 1 (
    pause
    exit /b 1
)
exit /b 0
