@echo off
cd /d "%~dp0"
call SETTINGS.bat
echo LIFT THE ROBOT. Close the Arduino IDE and the robot program first.
py -3.12 motor_test.py --port %PORT%
pause
