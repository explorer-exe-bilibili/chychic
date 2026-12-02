@echo off
rem ASCII only on purpose: cmd.exe reads this file as GBK.
rem Double-click to start the web teleop on Windows.
rem Extra arguments are passed through, e.g.:
rem     start_teleop.bat -Camera "" -Port sim
setlocal

rem Switch the console to UTF-8 so Chinese from Python/PowerShell shows correctly.
chcp 65001 >nul
set PYTHONIOENCODING=utf-8
set PYTHONUTF8=1

set "PS=powershell"
where pwsh >nul 2>nul
if not errorlevel 1 set "PS=pwsh"

%PS% -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_teleop.ps1" %*
if errorlevel 1 pause
endlocal
