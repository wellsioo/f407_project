@echo off
setlocal
cd /d "%~dp0"
set "rebuild="
if not exist "Gongxun.exe" set "rebuild=1"
set "buildMode="
if not exist "Tools\race_replay.c" set "buildMode=-HardwareOnly"
if not exist "Tools\race_time.c" set "buildMode=-HardwareOnly"
if not defined buildMode if not exist "Host\bin\Gongxun.Replay.exe" set "rebuild=1"
if defined rebuild (
    powershell.exe -NoProfile -ExecutionPolicy Bypass -File ".\Host\build.ps1" %buildMode%
    if errorlevel 1 (
        pause
        exit /b 1
    )
)
start "" "%~dp0Gongxun.exe"
