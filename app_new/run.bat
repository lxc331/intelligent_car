@echo off
setlocal
title ClawPi Data Dashboard
cd /d "%~dp0.."
set "PYEXE="
for %%C in (py python python3) do if not defined PYEXE where %%C >nul 2>nul && set "PYEXE=%%C"
if not defined PYEXE goto NOPY
if /i "%PYEXE%"=="py" (set "RUN=py -3") else (set "RUN=%PYEXE%")
%RUN% -m app_new.main --open
if errorlevel 1 pause
exit /b %errorlevel%
:NOPY
echo Python 3 was not found.
pause
exit /b 1
