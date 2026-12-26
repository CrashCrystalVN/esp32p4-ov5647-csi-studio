@echo off
cd /d "%~dp0"
echo Dang khoi dong OV5647 ESP32-P4 Web Dashboard...
python pc_viewer.py --http-port 8765
pause
