@echo off
rem Double-click to open the ESP32 BLE ranging GUI
cd /d "%~dp0"
py ble_gui.py
if errorlevel 1 pause
