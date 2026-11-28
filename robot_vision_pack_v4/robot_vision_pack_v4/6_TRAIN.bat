@echo off
cd /d "%~dp0"
echo Training takes 1-2 hours. Keep the laptop plugged in and do not close this window.
py -3.12 train_yolo.py
pause
