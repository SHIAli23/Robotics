# Robot vision v4: webcam → laptop → Arduino

The robot:
- stops for the **dog**,
- stops at a **red** card and slows down at **yellow**,
- drives on **green**,
- follows **lanes**, or drives straight with `TAPE=none`,
- optionally stops for anything closer than 15–20 cm, using the **distance sensor**.

Everything starts by **double-clicking a .bat file**. Change your settings (COM port, tape, camera) once in `SETTINGS.bat`.

## What's new in v4
- **Dog instead of LEGO.** The standard model already knows "dog", so it may work before training. Training on your own dog makes it reliable.
- **You can train the traffic lights too.** The trained model's lights are always checked against the real colour, and combined with the paper-card finder. That means:
  - a mistake by the model alone can't stop the robot;
  - the model can still catch a card the colour finder misses, for example one in shadow.
- **HD camera.** It records at 1280×720 with autofocus. The detector looks at the HD picture.
- **Lighting:** camera auto-exposure and white balance, plus its own white balance from the white and grey parts of the picture. Warm lamps and cold daylight no longer shift the colours.
- **Slower and safer:**
  - normal speed is 115 (it was 150);
  - the Arduino caps every wheel at 180;
  - a gentler start;
  - **ESC** = emergency stop, **+ / −** = faster / slower while driving;
  - the robot stops 0.4 s after the laptop goes quiet.
- **Distance sensor ready.** Set `#define USE_DISTANCE 1` in `robot_vision.ino` once it's wired. It needs the VL53L1X library by Pololu.
- Your old `vision_config.json` is fine. It keeps your colour calibration and resets the speeds to the new, slower ones.

## The files
| Double-click | What it does |
|---|---|
| `SETTINGS.bat` | **edit with Notepad**: PORT, TAPE, LIGHTS, CAM |
| `0_INSTALL.bat` | installs the Python packages (once per laptop) |
| `1_CALIBRATE.bat` | teaches it your card colours and tape for this room and light |
| `2_DRY_TEST.bat` | camera test; the wheels don't move |
| `3_DRIVE.bat` | drives the robot |
| `4_TAKE_PHOTOS.bat` | takes training photos |
| `5_LABEL_PHOTOS.bat` | draws boxes on the photos |
| `6_TRAIN.bat` | trains → `best.pt` (used automatically) |

Unzip everything into one folder. If you have a `best.pt` from the LEGO training, **don't copy it over**: until you train the dog, the standard model is used, and it already knows dogs.

## Keys while driving (click the video window first)
| Key | What it does |
|---|---|
| **SPACE** | pause / go (it starts paused) |
| **ESC** or **ENTER** | emergency stop |
| **+ / −** | faster / slower |
| **M** | manual: W A S D to drive, X to stop |
| **V** | debug view: grey boxes show what it ignores, and why |
| **Q** | quit; the robot stops |

## Training the dog and the lights
1. **`4_TAKE_PHOTOS`**: about 250 photos from the robot's camera. Press **A** for auto mode (a photo every 0.7 s) and slowly move the dog, card or robot.
   - dog alone, near and far, left, middle and right, facing different ways (~100)
   - card with only red / only yellow / only green showing (~30 each)
   - dog and card together (~20)
   - nothing, just the room (~30)
   - mix in different light: lamp on and off, daylight
2. **`5_LABEL_PHOTOS`**:
   - **1** = dog: draw a tight box around the whole dog.
   - **2 / 3 / 4** = red / yellow / green: draw a box around **just the coloured circle**.
   - **E** = empty photo, **SPACE** = save and go to the next one.
3. **`6_TRAIN`**: 1–2 hours. It makes `best.pt`, and keeps the previous model as `best_old.pt`.
4. **`2_DRY_TEST`**: check it, then **`3_DRIVE`**.

## Tuning (`vision_config.json`, Notepad)
| Setting | What it does |
|---|---|
| `base_speed` / `slow_speed` / `max_speed` | normal speed / speed at yellow / upper limit |
| `figure_min_h` | how close the dog must be before it stops (bigger = closer) |
| `path_width` | how central the dog must be (0.6 = middle 60 % of the picture) |
| `kp`, `kd`, `k_heading`, `turn_gain` | lane steering. If it wobbles: lower `kp`. If it's too lazy in curves: raise `kp` |
| `model_light_conf`, `model_light_colour` | how sure the trained model must be, and how much real colour must be in its box |
| `light_votes` / `light_window` | how many frames to confirm a light (4 of 8) |
| `obstacle_mm` | distance sensor stop distance (laptop side) |
| `auto_wb` | own white balance on/off |
