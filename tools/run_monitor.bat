@echo off
chcp 65001 >nul
cd /d "%~dp0"
python gyro_monitor.py
if errorlevel 1 pause
