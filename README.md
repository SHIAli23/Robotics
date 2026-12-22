# Robot – final version (Raspberry Pi 4 + ribbon camera + distance sensor + gyro)

One folder that works on **both** computers:

- **Raspberry Pi 4:** you run the `.sh` files, or the desktop icons that the install makes.
- **Laptop:** you double-click the `.bat` files, the same as before.

The Pi and the laptop each keep their own camera settings (`vision_config_pi.json` and `vision_config.json`).

```
ribbon camera ──> Raspberry Pi 4 (vision_drive.py) ──USB──> Arduino (robot_vision.ino v8) ──> 2× L298N ──> 4 motors
                                                              ├─ VL53L1X distance sensor (crash guard, 5 cm)
                                                              └─ MPU-6050 gyro (heading, turning, tilt)
```

## What the robot does (most important first)

1. **Tipped over or lifted** (gyro tilt over 35°): STOP until it's level again.
2. **Dog in its path**: STOP until the dog is gone.
3. **Something closer than 5 cm:** the Arduino brakes by itself (distance sensor). This still works if the Pi freezes.
4. **Red light**: STOP. **Stop sign**: wait 3 s. **Yellow**: drive slowly.
5. Otherwise it **follows the middle between the two white lines**.
   - If the road leaves the picture at a side, it turns after it. The gyro makes sure it never turns more than 75°.
   - If it doesn't see the road for a moment, the gyro keeps it going straight. Where the road ends (FINISH), it stops.

The gyro only adds safety. With no gyro data, everything works exactly as before.

---

## Wiring

| Part | Pin | Goes to |
|---|---|---|
| Front L298N | ENA, IN1, IN2, IN3, IN4, ENB | Arduino ~3, 4, 7, A2, 2, ~9 |
| Rear L298N | ENA, IN1, IN2, IN3, IN4, ENB | Arduino ~10, 8, 12, 5, 6, ~11 |
| VL53L1X | VIN / GND / SDA / SCL | **5V** / GND / A4 / A5 |
| MPU-6050 (GY-521) | VCC / GND / SDA / SCL | **5V** (shared 3-way WAGO with the VL53L1X VIN) / GND / SDA / SCL |
| Waveshare 5V regulator | VIN / GND | battery side (WAGOs) |
| Waveshare 5V regulator | VOUT / GND | Pi header pins **2 + 4** (5V) and **6 + 14** (GND) |
| Arduino | USB | any USB port of the Pi (this also powers the Arduino) |
| Ribbon camera | | Pi **CAMERA** socket |

- **SDA/SCL:** both sensors share them. On the Elegoo board, SDA/SCL are also the 2 holes after AREF: SDA is the first, SCL the last. Use those, or A4/A5.
- **MPU-6050:** mount it **flat and firm**, in any direction. Keep the robot **still for 2 s** after switching it on, while the gyro measures its zero point.
- **Never** power the Pi from the regulator and the USB-C charger at the same time.
- **The Pololu QTR line sensor isn't used.** The camera already follows the road, and the QTR array would need more pins and must sit only a few mm above the mat.

## Arduino (from the laptop, once)

1. Arduino IDE → Tools → Manage Libraries → install **VL53L1X by Pololu**. The MPU-6050 needs no library.
2. Open `robot_vision/robot_vision.ino` (v8) and upload it.
   - "not in sync" error: tap RESET when "Global variables use…" appears.
3. Serial Monitor at 115200 should show:
   - `DISTANCE SENSOR OK`
   - `GYRO OK`
   - `READY`
   - then lines like `D 312 0` and `I 0 0 1`

   Close the Serial Monitor afterwards.

You can switch a sensor off at the top of the file with `USE_DISTANCE 0` or `USE_IMU 0`.

---

## Raspberry Pi – first time (about 45 min, needs internet once)

1. **Copy this whole folder** to the Pi's Home folder (`/home/pi/robot_final`).
2. **Get internet** through phone USB tethering, a hotspot, or a network cable.
3. Open the Terminal and run:
   ```
   bash ~/robot_final/0_INSTALL_PI.sh
   ```
   It installs:
   - the camera, OpenCV and serial packages
   - the detector (ultralytics)
   - the fast copy of `best.pt`
   - the desktop icons

   Then restart: `sudo reboot`.
4. **Plug the Arduino's USB into the Pi.** Run **8_SENSOR_CHECK** (desktop icon, or `bash 8_SENSOR_CHECK.sh`). Work through its 3 tests:
   - **Hand 10 cm in front of the sensor:** it shows about 10 cm.
   - **Turn the robot LEFT by hand:** "turned" goes **up**. If it goes down, set `HEADING_FLIP = true` in the .ino and upload again.
   - **Tip it onto its side:** tilt goes up to about 90.
5. **7_MOTOR_TEST**: lift the robot first. It drives forward, back, left and right.
6. **CAMERA_MEASURE**, once for the new camera:
   - It asks for the lens height above the floor. Measure it with a ruler.
   - Put an A4 sheet (21 cm) 30 cm in front of the camera, **in the middle** of the picture.
   - **R** = turn the picture 180° if it's upside down.
   - Click the sheet's left edge, then its right edge.
   - Look at straight edges near the sides of the picture. If they're straight, press **N**. If they bend (fish-eye), press **F** and check they look straight now.
   - **S** = save.
7. **1_CALIBRATE** on the track. **4** + click the blue line, **1/2/3** + click the card colours, then **S**.
8. **2_DRY_TEST**: the robot on the road, wheels don't move. The cyan line must lie between the white lines.
   - On a straight, wait for "cam tilt ~X deg" and press **T** to save the camera angle.
9. **3_DRIVE**: robot at START, click the window, press **SPACE**.

**On the track with no screen or keyboard on the robot:** use **3_DRIVE_NO_SCREEN**. It drives off by itself
10 s after it's ready (`START_DELAY` in `SETTINGS.sh`). To stop it, **pick it up and tilt it** (more than 35°): the gyro stops the wheels at once.
It also stops by itself at the end of the road. The black-box videos are still saved in `runs/`.

To change things on the Pi, edit `SETTINGS.sh` (right-click → Text Editor). PORT is `auto` and finds the Arduino by itself. You can also set TAPE, LIGHTS, CAM and LITE.

If a `.sh` file opens as text when you double-click it, run it in the Terminal with `bash ~/robot_final/<name>.sh`. The install fixes this.

## The new camera and the training photos

All your old photos stay: `train_photos` (393 photos) and `train_data` (396 labelled). The new wide camera
sees colours and shapes a bit differently, so **add** about 80–120 photos with it. They're added to the old ones, nothing is replaced.

1. **4_TAKE_PHOTOS** on the Pi:
   - the dog near and far, left, middle and right
   - each card colour
   - the empty track

   The photos look exactly like what the robot sees: turned and straightened the same way. They're saved as `pi_*.jpg`.
2. **5_LABEL_PHOTOS** on the Pi or the laptop. It starts at the first photo that doesn't have boxes yet.
3. Copy the folder to the **laptop** and run **6_TRAIN.bat**. It takes 1–2 h; on the Pi it would take many hours.
4. Copy the new `best.pt` back to the Pi and run **SPEED_UP_MODEL** (`bash SPEED_UP_MODEL.sh`). That makes the Pi's fast detector copy.

## All the files

| Pi | Laptop | What it does |
|---|---|---|
| `0_INSTALL_PI.sh` | `0_INSTALL.bat` | install (once) |
| `SETTINGS.sh` | `SETTINGS.bat` | port, tape, lights, camera |
| `CAMERA_MEASURE.sh` | `CAMERA_MEASURE.bat` | measure the camera: view width, fish-eye, upside down, height |
| `1_CALIBRATE.sh` | `1_CALIBRATE.bat` | card colours + blue line for this room |
| `2_DRY_TEST.sh` | `2_DRY_TEST.bat` | camera test, wheels don't move |
| `3_DRIVE.sh` | `3_DRIVE.bat` | **drive** |
| `3_DRIVE_NO_SCREEN.sh` | – | drive with no screen: starts by itself after `START_DELAY` s |
| `4_TAKE_PHOTOS.sh` | `4_TAKE_PHOTOS.bat` | training photos |
| `5_LABEL_PHOTOS.sh` | `5_LABEL_PHOTOS.bat` | boxes on the photos |
| `6_TRAIN.sh` (slow) | `6_TRAIN.bat` | train → `best.pt` |
| `SPEED_UP_MODEL.sh` | – | fast copy of `best.pt` for the Pi (after every new `best.pt`) |
| `7_MOTOR_TEST.sh` | `7_MOTOR_TEST.bat` | motors only |
| `8_SENSOR_CHECK.sh` | `8_SENSOR_CHECK.bat` | distance sensor + gyro live |
| `8_SENSOR_VIEW.sh` | `8_SENSOR_VIEW.bat` | screen for the sensor-only robot (`sensor_only.ino`) |
| `9_SIMULATION.sh` | `9_SIMULATION.bat` | the same steering code on a simulated copy of your track |

## Keys while driving (click the video window first)

| Key | What it does |
|---|---|
| SPACE | go / pause (it starts paused). On go, "turned" restarts from 0 |
| ESC / ENTER | emergency stop (also saves the black-box video) |
| + / − | faster / slower |
| T | save the measured camera angle |
| B | save the last 10 s as a video in `runs/` |
| M | manual: W A S D to drive, X to stop |
| V | debug view |
| Q | quit (the robot stops) |

The bottom line of the video shows `distance: .. cm` and `gyro: turned .. deg tilt .. deg`.

## Settings (`vision_config_pi.json` on the Pi / `vision_config.json` on the laptop)

| Setting | Default | Meaning |
|---|---|---|
| `base_speed` | 115 | speed on straights (+ / − live) |
| `cam_height_mm`, `cam_tilt_deg`, `cam_hfov_deg` | measured | camera position: CAMERA_MEASURE and key T set these |
| `flip_camera` | false | camera mounted upside down |
| `fisheye`, `lens_hfov_deg`, `undistort_hfov_deg` | false, 120, 90 | fish-eye lens straightening |
| `use_gyro` | true | false = ignore the gyro |
| `tip_stop_deg` / `tip_ok_deg` | 35 / 15 | tilt that stops it / lets it go again |
| `search_max_deg` | 75 | the most it turns while searching a lost road |
| `hold_gain` | 0.03 | how strongly it keeps its direction when the road isn't seen |
| `pi_yolo_size`, `pi_det_rate` | 320, 6 | Pi detector picture size and checks per second |

Problems → **TROUBLESHOOTING.md**
