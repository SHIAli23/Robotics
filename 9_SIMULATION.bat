@echo off
cd /d "%~dp0"
echo Simulation of the track (no robot needed). Q = quit
py -3.12 sim\watch_sim.py
pause
