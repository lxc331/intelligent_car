@echo off
setlocal
title ClawPi Data Dashboard
cd /d "%~dp0"
set "PYEXE="
for %%C in (py python python3) do if not defined PYEXE where %%C >nul 2>nul && set "PYEXE=%%C"
if not defined PYEXE goto NOPY
if /i "%PYEXE%"=="py" (set "RUN=py -3") else (set "RUN=%PYEXE%")
echo Open http://127.0.0.1:8765/ in your browser.
%RUN% -m http.server 8765 --bind 127.0.0.1 --directory web
if errorlevel 1 pause
exit /b %errorlevel%
:NOPY
echo Python 3 was not found.
pause
exit /b 1
