@echo off
rem 双击这个文件就能在 Windows 上开网页遥控。
rem 参数直接往里传，例如：start_teleop.bat -Camera "" -Port COM3
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_teleop.ps1" %*
if errorlevel 1 pause
endlocal
