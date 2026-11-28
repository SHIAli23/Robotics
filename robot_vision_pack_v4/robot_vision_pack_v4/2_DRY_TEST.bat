@echo off
cd /d "%~dp0"
call SETTINGS.bat
echo Camera test - the wheels do NOT move. SPACE = go/pause, V = debug, Q = quit
py -3.12 vision_drive.py --dry-run --tape %TAPE% --lights %LIGHTS% --cam %CAM% %LITE%
pause
