@echo off
cd /d "%~dp0"
python tools\k210_upload.py %*
pause
