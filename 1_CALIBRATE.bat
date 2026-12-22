@echo off
cd /d "%~dp0"
call SETTINGS.bat
echo Hold the card in front of the ROBOT camera. 1 + click red, 2 + yellow, 3 + green, 4 + click the BLUE centre line, S save, Q quit
py -3.12 vision_drive.py --calibrate --lights %LIGHTS% --cam %CAM%
pause
