@echo off
cd /d "%~dp0"
call SETTINGS.bat
echo Measure the camera: object of known width (A4 = 21 cm) 30 cm in front, in the middle.
set /p WCM=Object width in cm [21]: 
if "%WCM%"=="" set WCM=21
set /p DCM=Distance lens to object in cm [30]: 
if "%DCM%"=="" set DCM=30
py -3.12 camera_measure.py --width-cm %WCM% --dist-cm %DCM% --cam %CAM%
pause
