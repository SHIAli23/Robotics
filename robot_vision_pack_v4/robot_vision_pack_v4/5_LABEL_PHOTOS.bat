@echo off
cd /d "%~dp0"
echo 1 dog, 2 red, 3 yellow, 4 green - drag a box - SPACE save+next - E empty photo - U undo - Q quit
py -3.12 label_photos.py
pause
