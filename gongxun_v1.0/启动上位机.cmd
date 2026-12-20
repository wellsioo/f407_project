@echo off
setlocal
cd /d "%~dp0"
if not exist "Gongxun.exe" (
    powershell.exe -NoProfile -ExecutionPolicy Bypass -File ".\Host\build.ps1"
    if errorlevel 1 (
        pause
        exit /b 1
    )
)
start "" "%~dp0Gongxun.exe"
