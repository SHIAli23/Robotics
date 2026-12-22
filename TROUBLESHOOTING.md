# If something goes wrong – quick fixes

## First: the black box
Every time you press **ESC**, or the robot stops with "end of road", the program saves the **last 10 seconds** as a video:
`runs/blackbox_<time>_esc.mp4` (or `_road_lost.mp4`). Press **B** to save one at any moment.
→ Send that video to Claude. It shows exactly what the camera saw and what the robot decided.

## Keys while driving (click the camera window first)
| Key | Does |
|---|---|
| SPACE | start / pause |
| ESC | emergency stop (+ saves the black box video) |
| + / − | faster / slower (10 per press) |
| T | save the measured camera angle (only when "cam tilt ~X deg" is shown) |
| B | save the last 10 s as a video |
| V | debug view |
| Q | quit |

## What the camera window shows
- **Green dots** = points on the two white lines it measured
- **Cyan line** = the middle between them – the robot follows this
- **cam tilt ~X deg** = camera angle measured from the white lines (on straight road)

## Symptom → fix
| What happens | Most likely reason | Fix |
|---|---|---|
| Stops on a crease / bump, top bar says **GO** | not enough power | the robot pushes itself after 0.6 s ("(stuck? extra push)"). If not enough: press **+** once or twice. Flatten / tape the mat. |
| Misses a tight turn, drives straight off | too fast for that turn | press **−** once or twice |
| Drives backwards | Arduino direction setting | `FLIP_FRONT` in `robot_vision.ino` (camera end must be the front) |
| Wobbles left-right on straights | camera angle setting wrong | stand on a straight, wait for "cam tilt ~X deg", press **T** |
| Cyan line not between the white lines | lighting / glare | run `1_CALIBRATE.bat`, key 4 + click the blue line, S |
| Jumps to the road next to it | two roads close together | already guarded; send the black box video |
| "STOP: end of road" in the middle of the track | road lost (glare, very sharp turn) | send the black box video |
| Says "crash guard" for nothing | distance sensor sees the mat | mount the sensor higher / level, or `GUARD_ENABLED 0` in the .ino |
| No green dots at all | camera points too high / too low | picture must show the road at the bottom edge and the mat ~0.5 m ahead, no room |
| Window freezes / "detector too slow" | computer busy | close other programs; `LITE=--lite` in SETTINGS.bat / SETTINGS.sh; Pi: run SPEED_UP_MODEL.sh |
| Upload "not in sync" | broken auto-reset on this Uno | Serial Monitor closed, tap reset when "Global variables use…" appears |

## Raspberry Pi
| What happens | Fix |
|---|---|
| `Ribbon camera not found` | ribbon in the **CAMERA** socket (not DISPLAY), blue strip towards the USB/Ethernet side on the Pi, away from the lens board on the camera. Test: `rpicam-hello -t 5000` in the Terminal |
| Picture upside down | CAMERA_MEASURE → **R** → S  (or `"flip_camera": true` in vision_config_pi.json) |
| Straight lines look bent, robot drives oddly in turns | fish-eye lens: CAMERA_MEASURE → **F** → S |
| `!! The robot programs are not installed yet` | `bash ~/robot_final/0_INSTALL_PI.sh` (needs internet) |
| `no permission` on /dev/ttyUSB0 | the install adds you to the "dialout" group – restart the Pi once (`sudo reboot`) |
| `Arduino NOT found` | USB cable into the Pi; check with `ls /dev/ttyUSB* /dev/ttyACM*` |
| `numpy.dtype size changed` / camera error after installing something | `source ~/robotenv/bin/activate` then `pip uninstall -y numpy` (the Pi's own numpy is used again) |
| Install stops: `Connection interrupted` / `incomplete-download` | phone hotspot dropped: keep the phone unlocked + plugged in, run `bash 0_INSTALL_PI.sh` again (finished parts are skipped) |
| Detector very slow ("det 1/s") | `bash SPEED_UP_MODEL.sh` (once per new best.pt), or `LITE=--lite` in SETTINGS.sh |
| Window doesn't open / Qt error | start from the desktop (not over SSH); the .sh files set `QT_QPA_PLATFORM=xcb` |
| Lightning bolt on the screen / Pi restarts while driving | too little power: regulator 5V wires short + thick, both 5V pins (2 + 4) and both GNDs used; no screen plugged into the Pi while driving |
| Double-click on a .sh opens a text editor | run it in the Terminal: `bash ~/robot_final/3_DRIVE.sh` (or use the desktop icons) |

## Sensors (8_SENSOR_CHECK)
| What happens | Fix |
|---|---|
| distance `--` | VL53L1X wires: VIN **5V** (3.3V caused restarts), GND, SDA, SCL |
| `NO GYRO DATA` / `GYRO NOT FOUND` | MPU-6050 wires: VCC 5V, GND, SDA, SCL (same SDA/SCL as the distance sensor) |
| turning LEFT makes "turned" go DOWN | `HEADING_FLIP = true` in robot_vision.ino, upload again |
| "turned" slowly runs away while standing | keep the robot still for 2 s after switching on (zero point); it re-learns it whenever it stands |
| `STOP: robot tipped over` for no reason | MPU-6050 loose (shakes) – fix it firmly; or raise `tip_stop_deg` |
| Everything stops when a sensor wire is touched | can't freeze any more (I2C timeout): the sensor is switched off and reconnected while standing |

## Settings you may change (vision_config_pi.json on the Pi, vision_config.json on the laptop)
| Setting | Default | Meaning |
|---|---|---|
| base_speed | 115 | normal speed (also + / − live) |
| min_speed | 95 | slowest speed in turns |
| cam_tilt_deg | measured | camera angle; measured automatically on straights (auto_tilt, key T saves) |
| cam_height_mm | measured | lens height above the floor (CAMERA_MEASURE) |
| track_follow | "white" | "white" = middle between the white lines, "blue" = blue centre line |
| boost_pwm | 70 | strength of the automatic push on creases |
| use_gyro | true | false = drive without using the gyro |
