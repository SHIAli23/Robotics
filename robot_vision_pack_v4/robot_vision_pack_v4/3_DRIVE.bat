@echo off
cd /d "%~dp0"
call SETTINGS.bat
echo CLOSE THE ARDUINO IDE FIRST.  Click the video window, SPACE = go/pause, ESC = emergency stop, +/- speed, Q = quit
py -3.12 vision_drive.py --port %PORT% --tape %TAPE% --lights %LIGHTS% --cam %CAM% %LITE%
pause
