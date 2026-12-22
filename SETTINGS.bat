@echo off
rem ===== change these once, all the other .bat files use them =====
rem Arduino port (see Arduino IDE -> Tools -> Port)
set PORT=COM5
rem what to follow: track (competition road: black road + blue centre line) / white / black / color / none
set TAPE=track
rem traffic lights: paper (drawn card) / glow (real LED lights) / model (only the trained model)
set LIGHTS=paper
rem webcam number: 0, or 1 if it opens the laptop camera
set CAM=0
rem slow laptop / program freezes: put --lite after the = sign  (set LITE=--lite)
set LITE=
