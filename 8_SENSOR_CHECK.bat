@echo off
cd /d "%~dp0"
call SETTINGS.bat
echo Checks the distance sensor + gyro (robot_vision.ino v8). Close the Arduino IDE first. Q = quit
py -3.12 sensor_check.py --port %PORT%
pause
