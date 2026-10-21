# AEGIS-4 vision: lanes, pedestrians, traffic light

## Install (once, needs internet only for this)
Windows laptop:
    pip install opencv-python numpy pyserial ultralytics
Raspberry Pi 5:
    sudo apt install -y python3-opencv python3-serial
    pip install ultralytics --break-system-packages

The first run with ultralytics downloads `yolov8n.pt` (6 MB). Keep that file in
this folder; after that everything runs offline.

## Run
    python robot_vision.py --list            # which camera number works
    python robot_vision.py --camera 0        # watch only, no motors

The window shows:
- green = pixels recognised as white line, blue/orange curves = left/right line
- yellow dot = lane centre the robot steers to
- boxes = people (yellow: seen, orange: in lane OR close, red: in lane AND close)
- red/green square = traffic light
- top bar = decision: DRIVE / SLOW - PEDESTRIAN / STOP - PEDESTRIAN /
  STOP - RED LIGHT / GAP - HOLD COURSE / STOP - LANE LOST
- L / R bars = wheel commands

Keys: SPACE motors on/off, m mask on/off, s snapshot, q quit.

## Drive the motors from the camera
1. Upload `robot_drive/robot_drive.ino` to the Arduino (same wiring as motor_test).
2. Note the Arduino port (Arduino IDE > Tools > Port, e.g. COM5). Close the Serial Monitor.
3. Wheels OFF the table, then:
       python robot_vision.py --camera 0 --serial COM5
4. Starts PAUSED. Press SPACE to let the wheels turn, SPACE again to stop.
   If the program or cable stops, the Arduino stops the motors within 0.3 s.

## Tuning (top of each file)
- `decision.py`: base_speed, slow_speed, kp/kd (steering strength), gap_time
- `lane_detector.py`: roi_top (how much of the image is road), look_ahead
- `traffic_light.py`: colour ranges and lamp size
- `robot_drive.ino`: MAX_PWM / MIN_PWM

## Not done yet
- The pedestrian detector finds people in general. It still has to be trained on
  photos of the real competition pedestrian and the fake objects (rules), then
  run with `--model your_model.pt`.
- Stop-zone / crosswalk position, blockbar and speed-limit zones.
