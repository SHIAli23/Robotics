@echo off
cd /d "%~dp0"
call SETTINGS.bat
echo Shows the distance sensor robot (sensor_only.ino must be uploaded). Close the Arduino IDE first. Q = close.
py -3.12 sensor_view.py --port %PORT%
pause
