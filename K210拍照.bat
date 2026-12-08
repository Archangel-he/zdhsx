@echo off
cd /d "%~dp0"
python tools\k210_camera.py
if errorlevel 1 pause
