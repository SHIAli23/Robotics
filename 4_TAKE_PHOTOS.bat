@echo off
cd /d "%~dp0"
call SETTINGS.bat
echo SPACE = photo, A = auto photo every 0.7 s, Q = quit
py -3.12 take_photos.py --cam %CAM%
pause
