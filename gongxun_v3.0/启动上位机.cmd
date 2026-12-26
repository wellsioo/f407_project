@echo off
setlocal
cd /d "%~dp0"
set "rebuild="
if not exist "Gongxun.exe" set "rebuild=1"
if not exist "Host\bin\Gongxun.Replay.exe" set "rebuild=1"
if defined rebuild (
    powershell.exe -NoProfile -ExecutionPolicy Bypass -File ".\Host\build.ps1"
    if errorlevel 1 (
        pause
        exit /b 1
    )
)
start "" "%~dp0Gongxun.exe"
