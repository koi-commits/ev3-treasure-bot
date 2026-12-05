@echo off
rem pbrun.cmd - one-shot: start the service, connect the EV3 over USB, run a
rem script, then stop the service again.
rem
rem Why one shot: this sandbox tears down the whole process tree when a shell
rem command ends, so the Pybricks background service cannot outlive a command
rem the way it normally would. Doing everything in one invocation is the
rem workable equivalent.
rem
rem Usage:  pbrun.cmd src\diag.py
setlocal
set "PROJ=%~dp0"
set "PB_RUNTIME_DIR=%PROJ%.pb\runtime"
set "PB_STATE_DIR=%PROJ%.pb\state"
set "USERPROFILE=%PROJ%.pb\home"
set "APPDATA=%USERPROFILE%\AppData\Roaming"
set "LOCALAPPDATA=%USERPROFILE%\AppData\Local"
if not defined EV3_PYTHON set "EV3_PYTHON=D:\python\python.exe"
if not defined EV3_PB_EXE set "EV3_PB_EXE=D:\python\Scripts\pb.exe"
if not exist "%EV3_PYTHON%" (
  echo [pbrun] Python missing at "%EV3_PYTHON%". See docs\lab-final-prompt.md.
  exit /b 1
)
if not exist "%EV3_PB_EXE%" (
  echo [pbrun] Pybricks CLI missing at "%EV3_PB_EXE%". See docs\lab-final-prompt.md.
  exit /b 1
)
set "PYTHONIOENCODING=utf-8"
set "PB_ENDPOINT=tcp://127.0.0.1:47823"
set PB_SERVICE_CMD="%EV3_PYTHON%" -m pb_service --idle-timeout 60
if not exist "%PB_RUNTIME_DIR%" mkdir "%PB_RUNTIME_DIR%"
if not exist "%PB_STATE_DIR%" mkdir "%PB_STATE_DIR%"
if not exist "%APPDATA%" mkdir "%APPDATA%"
if not exist "%LOCALAPPDATA%" mkdir "%LOCALAPPDATA%"

"%EV3_PB_EXE%" service start >nul 2>&1
if errorlevel 1 (
  echo [pbrun] Pybricks service failed to start. Check the CLI installation in docs\lab-final-prompt.md.
  exit /b 1
)

rem Hub name: it is whatever the brick calls itself, and the user can rename it
rem (Hamster on 2026-11-03, Platypus on 2026-11-10). Do not hard-code it: ask
rem `pb scan` and take the first real name, unless PB_HUB_NAME was passed in.
if not defined PB_HUB_NAME (
  for /f "usebackq delims=" %%H in (`call "%EV3_PB_EXE%" scan`) do (
    if not defined PB_HUB_NAME set "PB_HUB_NAME=%%H"
  )
)
echo %PB_HUB_NAME% | findstr /c:"No hubs" >nul && set "PB_HUB_NAME="
if not defined PB_HUB_NAME (
  echo [pbrun] no hub found - is the EV3 switched on and the USB cable plugged in?
  "%EV3_PB_EXE%" service stop >nul 2>&1
  exit /b 1
)
echo [pbrun] hub=%PB_HUB_NAME%

"%EV3_PB_EXE%" connect --hub %PB_HUB_NAME% --transport usb
if errorlevel 1 (
  echo [pbrun] connect failed
  exit /b 1
)

rem Clear any program left running by a previous (interrupted) session: the hub
rem refuses to store a new program while one is still resident ("The hub would
rem not store the program").
rem
rem Pass --hub explicitly: `pb stop` without it can leave the "hub in use"
rem selection cleared, which made the following `pb run` fail with
rem "No hub selected". Reconnecting afterwards is belt and braces.
"%EV3_PB_EXE%" stop --hub %PB_HUB_NAME% >nul 2>&1
rem NB: `timeout` needs a console on stdin; under a redirected stdin it prints
rem "Input redirection is not supported". ping is the portable 1-second sleep.
ping -n 2 127.0.0.1 >nul
"%EV3_PB_EXE%" connect --hub %PB_HUB_NAME% --transport usb >nul 2>&1

"%EV3_PB_EXE%" run %* --hub %PB_HUB_NAME% --wait
set "RUNRC=%ERRORLEVEL%"

"%EV3_PB_EXE%" service stop >nul 2>&1
exit /b %RUNRC%
