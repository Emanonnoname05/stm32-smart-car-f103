@echo off
cd /d "%~dp0"
python car_qt_controller.py
if errorlevel 1 pause
