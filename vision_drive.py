"""
vision_drive.py  (version 6 - Raspberry Pi 4 + ribbon camera + distance sensor + gyro)
The camera computer (Raspberry Pi 4, or the laptop) watches the road and drives the robot via the Arduino.

    camera --> this program (Pi / laptop) --> USB --> Arduino (robot_vision.ino v8) --> motors
                                                       Arduino also reads: VL53L1X distance + MPU-6050 gyro

WHAT IT DOES (most important first)
  1. robot tipped over / lifted (gyro tilt > 35 deg)  -> STOP until it is level again
  2. dog / figure / person in the robot's path        -> STOP until it is gone
  3. (distance sensor = last-moment CRASH GUARD on the Arduino, closer than 5 cm only - works on its own)
  4. RED traffic light                                -> STOP until it is no longer red
  5. STOP sign                                        -> stop 3 s, then drive on
  6. YELLOW traffic light                             -> drive slowly
  7. otherwise                                        -> follow the lane / the competition road (--tape track)
       road lost at a side -> turn after it, but (gyro) never more than 75 deg
       road not seen       -> keep going in the same direction (gyro keeps it straight), then STOP

CAMERAS
  --cam auto (default)  Raspberry Pi: the ribbon camera, laptop: webcam 0
  --cam pi / 0 / 1      choose yourself
  Camera mounted upside down -> "flip_camera": true.  Fish-eye lens -> CAMERA_MEASURE sets "fisheye".
  The Pi keeps its own settings in vision_config_pi.json (the laptop keeps vision_config.json).

RUN  (Pi: double-click the .sh files / desktop icons, laptop: the .bat files)
  python3 vision_drive.py --calibrate        teach it your card colours / tape (do this first!)
  python3 vision_drive.py --dry-run          camera + detection only, no Arduino
  python3 vision_drive.py                    drive (finds the Arduino by itself, starts PAUSED - SPACE to go)
  options: --tape track|white|black|color|none   --lights paper|glow|model   --cam pi|0|1   --port /dev/ttyUSB0|COM5
           --model best.pt|none   --lite

KEYS (drive window - click on it first)
  SPACE pause / go     ESC or ENTER emergency stop     + / - faster / slower     T save camera angle
  B save black-box video     M manual (W A S D drive, X stop)     V debug views     Q quit (robot stops)
"""
import argparse
import json
import math
import os
import sys
import threading
import time
from collections import deque

import cv2
import numpy as np

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

HERE = os.path.dirname(os.path.abspath(__file__))
LAPTOP_CONFIG = os.path.join(HERE, "vision_config.json")
PI_CONFIG = os.path.join(HERE, "vision_config_pi.json")      # the Pi has its own camera -> its own settings
ON_PI = os.path.exists("/proc/device-tree/model") and "raspberry" in open("/proc/device-tree/model").read().lower()
CONFIG_FILE = PI_CONFIG if ON_PI else LAPTOP_CONFIG
CAMERA_KEYS = {"cam_tilt_deg", "cam_height_mm", "cam_hfov_deg", "cam_ahead_mm", "exposure", "auto_exposure",
               "width", "height", "flip_camera", "fisheye", "lens_hfov_deg", "undistort_hfov_deg"}

# ======================================================================================
# DEFAULT SETTINGS  (vision_config.json overrides these; --calibrate writes that file)
# ======================================================================================
DEFAULTS = {
    # ---- driving ----
    "config_version": 16,
    "base_speed": 115,          # normal speed (0-255). Slower = better in hairpins; creases get an automatic push. Change live with + / - while driving
    "slow_speed": 100,          # speed at a yellow light
    "min_speed": 95,            # never slower than this while driving (motors stall below)
    "max_speed": 140,           # no wheel ever gets more than this (safety cap)
    "manual_turn": 150,         # wheel speed when turning with A / D in manual mode
    "turn_gain": 95,           # how strongly steering changes the wheel speeds
    "kp": 1.0,                  # steering: reaction to being off-centre
    "kd": 0.15,                 # steering: damping (stops left-right wobble)
    "k_heading": 0.6,           # steering: reaction to the lane bending ahead
    "curve_slowdown": 0.6,      # slow down this much (fraction) in sharp curves
    "accel": 300,               # max change of a wheel speed per second (smooth starts)
    "stop_sign_wait": 3.0,
    "stop_sign_ignore": 6.0,
    "lane_lost_stop": 1.0,      # seconds without a lane before stopping

    # ---- camera ----
    "width": 1280, "height": 720,   # ask the webcam for HD (falls back if it can't)
    "proc_width": 640,          # pictures are shrunk to this width for lanes/lights (fast + steady)
    "auto_wb": True,            # even out the colour of the room light (yellow lamps, blue daylight)
    "auto_exposure": True,      # False = fixed exposure below (better for LED lights)
    "exposure": -6,             # fixed exposure 2^x seconds: -6 = 1/64 s (bright) ... -10 = 1/1024 s (dark)
    "flip_camera": False,       # True = the camera is mounted upside down (picture turned 180 degrees)
    "fisheye": False,           # True = wide-angle FISH-EYE lens (straight lines look bent): the picture is straightened
    "lens_hfov_deg": 120,       # fish-eye only: real width of the lens view in degrees (CAMERA_MEASURE finds it)
    "undistort_hfov_deg": 90,   # fish-eye only: width of the straightened picture (then cam_hfov_deg = this)
    # ---- Raspberry Pi (used automatically when the program runs on a Pi) ----
    "pi_width": 640, "pi_height": 480,  # Pi ribbon camera picture size (whole sensor view, 4:3)
    "pi_yolo_size": 320,        # Pi: smaller detector picture = 3-4x faster (export the model with the same size)
    "pi_det_rate": 6,           # Pi: object detector at most 6x per second (leaves CPU for the road finder)

    # ---- MPU-6050 gyro on the Arduino (robot_vision.ino v8) ----
    "use_gyro": True,           # use the gyro when the Arduino sends it (no gyro -> everything works as before)
    "tip_stop_deg": 35,         # tilted more than this (tipped over / picked up sideways) -> STOP
    "tip_ok_deg": 15,           # ... drives again once it is back below this
    "search_max_deg": 75,       # searching a lost road: never turn more than this (no spinning around)
    "hold_gain": 0.03,          # road not seen: keep the direction it had (steer per degree of drift)

    # ---- traffic lights ----
    "light_zone": 0.85,         # search the top 85 % of the picture
    "lamp_min_v": 190,          # a lamp pixel must be at least this bright
    "lamp_core_v": 235,         # the brightest part of a lamp must reach this (it GLOWS)
    "lamp_contrast": 60,        # lamp must be this much brighter than its surroundings
    "lamp_hot_frac": 0.35,      # at least 35 % of the lamp must be near full brightness (shiny objects aren't)
    "lamp_min_area": 20,        # pixels (far away lamps are small)
    "lamp_max_area_frac": 0.03, # bigger than 3 % of the picture = not a lamp
    "lamp_min_circ": 0.45,      # roundness 0..1
    "color_min_s": 70,          # coloured ring pixels must be this saturated
    "need_glow": True,          # lamp needs a white-hot centre or a glow halo (rejects red paper etc.)
    "need_housing": True,       # lamp must sit in a DARK surround (traffic-light box). False = any background
    "housing_max_v": 95,        # "dark" = surround brightness at most this
    "hue": {                    # OpenCV hue 0-179; red wraps around 0
        "red":    [[0, 10], [165, 179]],
        "yellow": [[14, 36]],
        "green":  [[40, 100]],
    },
    # ---- paper traffic lights (--lights paper): coloured circles drawn on white paper ----
    "light_mode": "glow",       # "glow" = real lamps, "paper" = drawn/printed circles
    "paper_min_s": 55,          # crayon/marker colour must be at least this saturated
    "paper_min_v": 75,
    "paper_min_area": 250,      # pixels (smaller = sees the card from further away)
    "paper_max_frac": 0.30,
    "paper_min_circ": 0.80,
    "paper_bg_max_s": 60,       # the card around the circle must be white/grey ...
    "paper_bg_min_v": 95,       # ... and not dark
    "paper_bg_frac": 0.60,      # ... on at least 60 % of the ring around the circle
    "light_window": 8,          # look at the last 8 frames ...
    "light_votes": 4,           # ... a colour needs 4 of them to be accepted (LEDs flicker on camera)
    "light_keep_votes": 2,      # ... and stays accepted while it is in at least 2 of them

    # ---- lanes ----
    "lane_top": 0.55,           # lanes are searched below this line (fraction of height)
    "white_min_v": 150,         # white tape: at least this bright (after evening out) ...
    "white_delta": 45,          # ... and this much brighter than the floor
    "white_max_s": 80,          # ... and not strongly coloured
    "black_max_v": 90,          # black tape: at most this bright ...
    "black_delta": 45,          # ... and this much darker than the floor
    "tape_hsv": [[0, 0, 0], [179, 255, 255]],   # --tape color: set by --calibrate
    "lane_rows": 8,
    # --- --tape track: black road with a BLUE centre line on a white mat (the competition track) ---
    "track_top": 0.35,          # the road is searched below this line (fraction of picture height)
    "track_bands": 12,          # horizontal slices, bottom -> top
    "blue_hsv": [[92, 60, 40], [132, 255, 255]],   # blue centre line (key 4 in --calibrate sets it)
    "road_max_v": 140,          # black road: darker than this ...
    "road_rel_v": 0.6,          # ... and darker than 60 % of the mat's brightness (glare on the road still counts)
    "track_style": "white_road",  # white_road = NEW mat: white road between two BLACK lines (Dec 2026)
                                  # black_road = old mat: black road, white edge lines, blue centre line
    "line_max_mm": 45,          # white_road: a black edge line is at most this wide on the floor
    "line_rel_v": 0.60,         # white_road: black line = darker than 60 % of the mat's brightness
    "road_mm_white": 260,       # white_road: distance between the two black lines (first guess - learned while driving)
    "track_follow": "white",    # white = middle between the two WHITE lane lines (teacher's rule); blue = the blue centre line
    "track_lane_mm": 100,       # distance between the two white lines on the floor (first guess - learned while driving)
    "white_rel_v": 0.80,
    "white_max_mm": 22,         # a white lane line is at most this wide on the floor (the mat between two roads is wider)        # white line = at least 80 % as bright as the mat
    "track_swing": 0.06,        # chain stops when it swings back sideways more than this (share of width)
    "track_frame_jump": 0.22,   # road bottom may move at most 22 % of the width between two pictures
    "track_keep_frames": 12,     # ... for up to 8 pictures (0.8 s); after that the road is searched again freely
    "blackbox_s": 10,           # the last 10 s of driving are kept and saved as a video on ESC / road lost / key B
    "stall_diff": 1.2,          # picture changes less than this while driving = stuck (on a crease)
    "stall_s": 0.5,             # ... for this long -> extra push
    "boost_s": 0.5,             # push length (s)
    "boost_pwm": 70,            # push strength (added to both sides)
    "road_max_w_mm": 300,      # dark area wider than this on the floor = not the road (floor past the mat edge)
    "track_jump": 0.16,         # a point may move at most 16 % of the width from the slice below it
    "track_aim_band": 6,        # aim point = this slice (or the farthest one seen)
    # camera on the robot (MEASURE THESE - used to turn picture points into floor positions in mm)
    "cam_tilt_deg": 40,         # how far the webcam looks DOWN (0 = straight ahead). Measured 17 Dec (ruler + white lines): ~40
    "auto_tilt": True,          # measure the camera angle from the white lines on straights and use it (within +-12 deg)
    "cam_height_mm": 135,       # height of the camera lens above the floor (worked out from the white lines: ~13.5 cm)
    "cam_ahead_mm": 80,         # how far the lens is in front of the middle of the robot
    "cam_hfov_deg": 74,         # camera picture width in degrees (measured with a 28 cm object 30 cm away: ~74)
    "wheel_base_mm": 206,       # left-right wheel distance (x ~1.4 for skid steering)
    # steering = road curvature + corrections, all measured at the middle of the robot
    "track_lc_mm": 180,         # how quickly it corrects being off-centre / at an angle (smaller = harder)
    "track_k_curv": 1.0,        # how much the road's own curve is followed (feed-forward)
    "track_exit_gain": 0.004,
    "track_blue_over_single": False,
    "track_exit_min_steer": 0.0, # when the road leaves the picture at a side, steer at least this much that way   # extra curvature (1/mm) when the road leaves the picture at a side
    "track_steer_max": 1.6,     # limit for the steering value
    "track_fit_mm": 350,        # the road curve is fitted over the nearest 35 cm that the camera sees
    "track_light_y": 0.55,      # track: traffic lights only count in the UPPER 55 % of the picture
                                # (the mat has printed red / yellow dots on the floor - never a light)
    "track_min_conf": 0.2,      # at least ~3 of 12 slices must see the road
    "search_s": 1.0,            # road lost at a side: turn that way for up to this long (short: never a U-turn) ...
    "search_turn": 125,         # ... with this wheel speed (turning on the spot)
    "track_gap_s": 0.4,
    "track_hold_turn": 0.0,     # after that gap: keep this share of the last turn while the road is not seen         # road lost in the middle: keep going straight this long (gaps), then stop
    "tape_min_px": 3,
    "tape_max_frac": 0.15,      # a tape crossing wider than 15 % of the picture is not tape

    # ---- objects (YOLO) ----
    "yolo_conf": 0.55,
    "dog_conf": 0.75,           # the dog needs at least this certainty
    "max_box_w": 0.85,          # boxes wider than 85 % AND taller than 70 % of the picture are ignored
    "yolo_size": 640,           # bigger = sees small/far things better (train with the same size)
    "person_min_h": 0.12,       # a real person's box must be at least 12 % of picture height (= close)
    "figure_min_h": 0.09,       # dog / figure box must be at least 9 % of picture height (stops ~60-70 cm before it)
    "path_width": 0.60,         # ... and overlap the middle 60 % of the picture (= in our way)
    "obj_window": 4, "obj_votes": 2,   # dog seen in 2 of the last 4 checks -> STOP (fast reaction)
    "det_max_rate": 12,         # object detector runs at most 12x per second (laptop stays responsive)
    "model_light_conf": 0.45,   # trained traffic-light classes must be at least this sure ...
    "model_light_colour": 0.15, # ... AND at least 15 % of their box must really have that colour
}

PERSON_NAMES = {"person", "dog", "lego", "lego figure", "lego_figure", "minifigure", "figure", "pedestrian"}
LIGHT_NAMES = {"traffic light", "traffic_light"}
STOP_NAMES = {"stop sign", "stop", "stop_sign"}
COLOR_NAMES = {"red": {"red", "red light", "red_light"},
               "yellow": {"yellow", "yellow light", "yellow_light"},
               "green": {"green", "green light", "green_light"}}
BGR = {"red": (0, 0, 255), "yellow": (0, 215, 255), "green": (0, 200, 0)}


def load_config():
    cfg = json.loads(json.dumps(DEFAULTS))
    src = CONFIG_FILE
    if ON_PI and not os.path.exists(PI_CONFIG) and os.path.exists(LAPTOP_CONFIG):
        src = LAPTOP_CONFIG                                   # first start on the Pi: take the laptop's colours
    if os.path.exists(src):
        try:
            with open(src) as f:
                user = json.load(f)
            if src != CONFIG_FILE:
                user = {k: v for k, v in user.items() if k not in CAMERA_KEYS}   # other camera -> measure again
                print("First start on the Pi: using the laptop's colour calibration, Pi camera settings start fresh")
            if user.get("config_version", 0) < DEFAULTS["config_version"]:
                # file from an older version: keep only what calibration measured, new defaults for the rest
                keep = {"hue", "paper_min_s", "paper_min_v", "lamp_core_v", "lamp_min_v", "color_min_s",
                        "tape_hsv", "blue_hsv", "auto_exposure", "exposure", "light_mode",
                        "flip_camera", "fisheye", "lens_hfov_deg", "undistort_hfov_deg"}
                user = {k: v for k, v in user.items() if k in keep}
                print("Old vision_config.json: kept your calibration, new speeds / settings")
            for k, v in user.items():
                if k == "hue" and isinstance(v, dict):
                    cfg["hue"].update(v)
                else:
                    cfg[k] = v
            print("Loaded", src)
        except Exception as e:
            print("Could not read vision_config.json (", e, ") - using defaults")
    return cfg


def save_blackbox(frames, why):
    """Write the last seconds of driving to runs/blackbox_<time>_<why>.mp4 - send this video when it goes wrong."""
    if len(frames) < 5:
        return time.time()
    os.makedirs(os.path.join(HERE, "runs"), exist_ok=True)
    path = os.path.join(HERE, "runs", time.strftime("blackbox_%H%M%S_") + why + ".mp4")
    try:
        h, w = frames[0].shape[:2]
        vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), 10, (w, h))
        for f in list(frames):
            vw.write(f)
        vw.release()
        print(time.strftime("%H:%M:%S"), "BLACK BOX video saved:", path)
    except Exception as e:
        print("could not save the black box video:", e)
    return time.time()


def save_config(cfg):
    with open(CONFIG_FILE, "w") as f:
        json.dump(cfg, f, indent=2)
    print("Saved", CONFIG_FILE)


# ======================================================================================
# CAMERA (own thread - always hands out the newest picture)
#   * Raspberry Pi ribbon camera (picamera2)  -> --cam pi     (also chosen by --cam auto on the Pi)
#   * USB webcam                              -> --cam 0 / 1  (laptop)
#   * every picture is turned / straightened here, so the program, the photos for training and the
#     calibration all see exactly the same picture
# ======================================================================================
def is_raspberry_pi():
    try:
        with open("/proc/device-tree/model") as f:
            return "raspberry pi" in f.read().lower()
    except Exception:
        return False


def pi_camera_present():
    try:
        from picamera2 import Picamera2
        return len(Picamera2.global_camera_info()) > 0
    except Exception:
        return False


class Camera:
    def __init__(self, source, cfg):
        self.cfg = cfg
        self.proc_width = cfg.get("proc_width", 640)
        self.picam, self.cap, self.maps = None, None, None
        src = str(source).strip().lower()
        if src in ("auto", "pi", "picam", "ribbon"):
            if pi_camera_present():
                self._open_pi(cfg)
            elif src != "auto":
                sys.exit("Ribbon camera not found.\n  - Is the ribbon in the CAMERA socket (not DISPLAY), blue strip the right way?\n"
                         "  - Test it in the Terminal:  rpicam-hello -t 5000\n"
                         "  - picamera2 missing?  sudo apt install -y python3-picamera2")
            else:
                src = "0"
        if self.picam is None:
            self._open_usb(int(src) if src.isdigit() else 0, cfg)
        self.frame, self.stamp, self.lock, self.running = None, 0.0, threading.Lock(), True
        threading.Thread(target=self._loop, daemon=True).start()
        t0 = time.time()
        while self.frame is None and time.time() - t0 < 8:
            time.sleep(0.05)
        if self.frame is None:
            sys.exit("Camera opened but gives no picture. Close other camera programs (or reboot), "
                     "or try another camera (--cam 1 / --cam pi)")
        extra = (" turned 180" if cfg.get("flip_camera") else "") + \
                (f", fish-eye straightened to {cfg.get('undistort_hfov_deg')} deg" if cfg.get("fisheye") else "")
        print(f"Camera: {self.kind}  {self.frame.shape[1]} x {self.frame.shape[0]}{extra}")

    # ---------- Raspberry Pi ribbon camera ----------
    def _open_pi(self, cfg):
        from picamera2 import Picamera2
        self.kind = "Pi ribbon camera"
        self.picam = Picamera2()
        want = (int(cfg["width"]) // 2 * 2, int(cfg["height"]) // 2 * 2)
        # use the sensor mode that sees the WHOLE picture (widest view), not a cropped zoom
        mode = None
        try:
            modes = self.picam.sensor_modes
            def area(m):
                c = m.get("crop_limits") or (0, 0, m["size"][0], m["size"][1])
                return c[2] * c[3]
            best = max(area(m) for m in modes)
            full = [m for m in modes if area(m) >= 0.95 * best]
            fast = [m for m in full if m.get("fps", 30) >= 25] or full
            mode = min(fast, key=lambda m: m["size"][0] * m["size"][1])
        except Exception:
            pass
        conf = None
        for how in ("sensor", "raw", "none"):
            try:
                kw = dict(main={"size": want, "format": "RGB888"}, buffer_count=4,
                          controls={"FrameRate": 30})
                if mode is not None and how == "sensor":
                    kw["sensor"] = {"output_size": mode["size"], "bit_depth": mode.get("bit_depth", 10)}
                elif mode is not None and how == "raw":
                    kw["raw"] = {"size": mode["size"]}
                conf = self.picam.create_video_configuration(**kw)
                self.picam.configure(conf)
                break
            except Exception:
                conf = None
        if conf is None:
            self.picam.configure(self.picam.create_video_configuration(main={"size": want, "format": "RGB888"}))
        self.picam.start()
        time.sleep(0.5)
        self.set_exposure(cfg["auto_exposure"], cfg["exposure"])

    # ---------- USB webcam ----------
    def _open_usb(self, index, cfg):
        self.kind = f"USB webcam {index}"
        api = cv2.CAP_DSHOW if sys.platform.startswith("win") else (cv2.CAP_V4L2 if sys.platform.startswith("linux") else cv2.CAP_ANY)
        self.cap = cv2.VideoCapture(index, api)
        if not self.cap.isOpened():
            self.cap = cv2.VideoCapture(index)
        if not self.cap.isOpened():
            sys.exit(f"Camera {index} not found. Try --cam 1 (laptop) or --cam pi (Raspberry Pi ribbon camera)")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # needed for HD at 30 fps over USB
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg["width"])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg["height"])
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.cap.set(cv2.CAP_PROP_AUTOFOCUS, 1)
        self.cap.set(cv2.CAP_PROP_AUTO_WB, 1)
        self.set_exposure(cfg["auto_exposure"], cfg["exposure"])

    def set_exposure(self, auto, value):
        """value = like the webcam setting: -6 means 1/64 s (2^-6 s), -8 = 1/256 s (darker) ..."""
        if self.picam is not None:
            try:
                if auto:
                    self.picam.set_controls({"AeEnable": True})
                else:
                    us = int(min(33000, max(100, 1e6 * 2.0 ** float(value))))
                    self.picam.set_controls({"AeEnable": False, "ExposureTime": us, "AnalogueGain": 2.0})
            except Exception as e:
                print("could not set the exposure:", e)
            return
        if sys.platform.startswith("win"):
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.75 if auto else 0.25)
        else:
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3 if auto else 1)
        if not auto:
            self.cap.set(cv2.CAP_PROP_EXPOSURE, value)

    def fix(self, f):
        """Same correction for every picture: turn 180 (camera mounted upside down), straighten a fish-eye lens."""
        return fix_picture(f, self.cfg, self)

    def _grab(self):
        if self.picam is not None:
            f = self.picam.capture_array("main")
            if f is None:
                return False, None
            if f.ndim == 3 and f.shape[2] == 4:
                f = f[:, :, :3]
            return True, np.ascontiguousarray(f)
        return self.cap.read()

    def _loop(self):
        fails = 0
        while self.running:
            try:
                ok, f = self._grab()
            except Exception as e:
                ok, f = False, None
                if fails == 0:
                    print("camera read error:", e)
            if ok:
                fails = 0
                f = self.fix(f)
                with self.lock:
                    self.frame, self.stamp = f, time.time()
            else:
                fails += 1
                time.sleep(0.02)
                if fails > 100:
                    print("Camera stopped giving pictures (ribbon loose?)")
                    fails = 0

    def read_full(self):
        """Full-quality picture (for the object detector)."""
        with self.lock:
            return (None, 0.0) if self.frame is None else (self.frame.copy(), self.stamp)

    def read(self):
        """Picture shrunk to proc_width (for lanes, lights and the screen)."""
        f, t = self.read_full()
        if f is not None and f.shape[1] > self.proc_width:
            h = int(round(f.shape[0] * self.proc_width / f.shape[1]))
            f = cv2.resize(f, (self.proc_width, h), interpolation=cv2.INTER_AREA)
        return f, t

    def close(self):
        self.running = False
        time.sleep(0.1)
        try:
            if self.picam is not None:
                self.picam.stop()
                self.picam.close()
            if self.cap is not None:
                self.cap.release()
        except Exception:
            pass


def fisheye_maps(w, h, lens_hfov, out_hfov):
    """Maps that turn a fish-eye picture (equidistant lens, lens_hfov degrees wide) into a normal
    'straight lines stay straight' picture out_hfov degrees wide. Same size, centre stays the centre."""
    f_in = (w / 2.0) / math.radians(lens_hfov / 2.0)                 # fish-eye: distance from centre = f * angle
    f_out = (w / 2.0) / math.tan(math.radians(out_hfov / 2.0))       # normal lens: distance = f * tan(angle)
    K = np.array([[f_in, 0, w / 2.0], [0, f_in, h / 2.0], [0, 0, 1]], np.float64)
    Kn = np.array([[f_out, 0, w / 2.0], [0, f_out, h / 2.0], [0, 0, 1]], np.float64)
    return cv2.fisheye.initUndistortRectifyMap(K, np.zeros(4), np.eye(3), Kn, (w, h), cv2.CV_16SC2)


def fix_picture(f, cfg, holder):
    """Turn / straighten one picture. `holder` keeps the straightening maps (any object with a .maps field)."""
    if f is None:
        return f
    if cfg.get("flip_camera"):
        f = cv2.rotate(f, cv2.ROTATE_180)
    if cfg.get("fisheye"):
        h, w = f.shape[:2]
        key = (w, h, cfg["lens_hfov_deg"], cfg["undistort_hfov_deg"])
        if getattr(holder, "maps", None) is None or holder.maps[0] != key:
            holder.maps = (key, fisheye_maps(w, h, cfg["lens_hfov_deg"], cfg["undistort_hfov_deg"]))
        m1, m2 = holder.maps[1]
        f = cv2.remap(f, m1, m2, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
    return f


# ======================================================================================
# TRAFFIC LIGHTS
# ======================================================================================
def hue_mask(h, ranges):
    m = np.zeros(h.shape, bool)
    for lo, hi in ranges:
        m |= (h >= lo) & (h <= hi)
    return m


def white_balance(frame, cfg):
    """Even out the room's light colour (warm lamps / cold daylight / camera tint).
    The brightest, not-too-colourful parts of the picture (walls, floor, the white card) are taken as
    'white'; coloured things (the circles, a red ball) are left out, so they can't fool it."""
    if not cfg.get("auto_wb", True):
        return frame
    small = cv2.resize(frame, (96, 72), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    s_, v_ = hsv[:, :, 1], hsv[:, :, 2]
    cand = (s_ < 140) & (v_ > 60) & (v_ < 250)
    if cand.mean() < 0.05:
        return frame
    vth = np.percentile(v_[cand], 60)
    sel = cand & (v_ >= vth)
    sth = np.percentile(s_[sel], 70)                # drop the most colourful of the bright pixels
    sel &= s_ <= sth
    if sel.sum() < 30:
        return frame
    m = np.median(small[sel].reshape(-1, 3).astype(np.float32), 0) + 1.0
    gains = np.clip(m.max() / m, 1.0, 1.6)          # only lift the weak channels (never darken)
    gains /= max(1.0, gains.max() / 1.6)
    if np.all(gains < 1.03):
        return frame
    lut = np.stack([np.clip(np.arange(256) * g, 0, 255) for g in gains], 1).astype(np.uint8)
    return cv2.merge([cv2.LUT(frame[:, :, i], lut[:, i]) for i in range(3)])


class LightFinder:
    """Finds glowing round lamps and decides their colour."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.history = deque(maxlen=cfg["light_window"])
        self.current = None
        self.rejected = []

    def candidates(self, frame, box=None):
        c = self.cfg
        H, W = frame.shape[:2]
        if box is not None:
            x1, y1, x2, y2 = [int(v) for v in box]
            pad = int(0.1 * max(x2 - x1, y2 - y1))
            x1, y1, x2, y2 = max(0, x1 - pad), max(0, y1 - pad), min(W, x2 + pad), min(H, y2 + pad)
        else:
            x1, y1, x2, y2 = 0, 0, W, int(H * c["light_zone"])
        roi = frame[y1:y2, x1:x2]
        if roi.size == 0:
            return []
        hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (3, 3), 0), cv2.COLOR_BGR2HSV)
        h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        bright = (v >= c["lamp_min_v"]).astype(np.uint8)
        bright = cv2.morphologyEx(bright, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        n, labels, stats, cents = cv2.connectedComponentsWithStats(bright, 8)
        max_area = c["lamp_max_area_frac"] * W * H
        out = []
        self.rejected = []
        for i in range(1, n):
            bx, by, bw, bh, area = stats[i]
            if area < c["lamp_min_area"] or area > max_area:
                continue
            if not 0.4 <= bw / float(bh) <= 2.5:
                continue
            blob = (labels[by:by + bh, bx:bx + bw] == i).astype(np.uint8)
            cnts, _ = cv2.findContours(blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            hull = cv2.convexHull(max(cnts, key=cv2.contourArea))
            per = cv2.arcLength(hull, True)
            circ = 4 * np.pi * cv2.contourArea(hull) / (per * per) if per > 0 else 0
            if circ < c["lamp_min_circ"]:
                continue
            # --- it must GLOW: very bright core, much brighter than the surroundings ---
            r = int(max(bw, bh) * 0.9) + 3
            sx1, sy1 = max(0, bx - r), max(0, by - r)
            sx2, sy2 = min(roi.shape[1], bx + bw + r), min(roi.shape[0], by + bh + r)
            lab = labels[sy1:sy2, sx1:sx2] == i
            vv = v[sy1:sy2, sx1:sx2]
            lamp_v = vv[lab]
            near = cv2.dilate(lab.astype(np.uint8), np.ones((5, 5), np.uint8), iterations=2).astype(bool)
            ring = ~near
            if ring.sum() < 10:
                continue
            core = np.percentile(lamp_v, 90)
            hot = float((lamp_v >= c["lamp_core_v"] - 15).mean())   # lit lamps are bright almost everywhere
            surround = np.median(vv[ring])
            if core < c["lamp_core_v"] or core - surround < c["lamp_contrast"] or hot < c["lamp_hot_frac"]:
                self.rejected.append(((x1 + bx, y1 + by, bw, bh), "not bright"))
                continue
            if c["need_housing"] and box is None and surround > c["housing_max_v"]:
                self.rejected.append(((x1 + bx, y1 + by, bw, bh), "no dark box"))
                continue
            # --- colour: vote with the saturated pixels on and just around the lamp ---
            halo = cv2.dilate(lab.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=3).astype(bool)
            hh, ss, vv2 = h[sy1:sy2, sx1:sx2], s[sy1:sy2, sx1:sx2], vv
            sel = halo & (ss >= c["color_min_s"]) & (vv2 >= 100)
            if sel.sum() < max(4, 0.1 * area):
                continue
            votes = {k: int(hue_mask(hh[sel], rng).sum()) for k, rng in c["hue"].items()}
            colour = max(votes, key=votes.get)
            if votes[colour] < 0.5 * sel.sum():
                self.rejected.append(((x1 + bx, y1 + by, bw, bh), "mixed colour"))
                continue                                    # mixed colours = not a clean lamp
            # --- a real lamp has a white-hot centre OR light spilling around it (glow halo).
            #     Paper, plastic, clothes are flat: evenly coloured with a sharp edge. ---
            white_core = ((vv >= c["lamp_core_v"]) & (ss < 90) & lab).sum() >= max(2, 0.04 * area)
            band = halo & ~lab
            spill = band & (ss >= c["color_min_s"]) & (vv2 >= 90) & hue_mask(hh, c["hue"][colour])
            halo_frac = spill.sum() / float(max(1, band.sum()))
            if c["need_glow"] and not (white_core or halo_frac >= 0.5):
                self.rejected.append(((x1 + bx, y1 + by, bw, bh), "no glow"))
                continue
            score = area * (core - surround) / 255.0
            out.append({"colour": colour, "box": (x1 + bx, y1 + by, bw, bh), "score": score})
        return out

    def candidates_paper(self, frame, box=None):
        """Filled coloured circles on white paper (drawn / printed traffic light)."""
        c = self.cfg
        H, W = frame.shape[:2]
        self.rejected = []
        if box is not None:
            x1, y1, x2, y2 = [int(v) for v in box]
            x1, y1, x2, y2 = max(0, x1), max(0, y1), min(W, x2), min(H, y2)
        else:
            x1, y1, x2, y2 = 0, 0, W, int(H * c["light_zone"])
        roi = frame[y1:y2, x1:x2]
        if roi.size == 0:
            return []
        hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2HSV)
        h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        coloured = (s >= c["paper_min_s"]) & (v >= c["paper_min_v"])
        lowsat = s <= c["paper_bg_max_s"]
        k = max(3, int(min(W, H) * 0.015) | 1)
        out = []
        for colour, rng in c["hue"].items():
            m = (coloured & hue_mask(h, rng)).astype(np.uint8) * 255
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))  # fill crayon gaps
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in cnts:
                area = cv2.contourArea(cnt)
                bx, by, bw, bh = cv2.boundingRect(cnt)
                if area < c["paper_min_area"] or area > c["paper_max_frac"] * W * H:
                    continue
                hull = cv2.convexHull(cnt)
                per = cv2.arcLength(hull, True)
                circ = 4 * np.pi * cv2.contourArea(hull) / (per * per) if per > 0 else 0
                solid = area / max(1.0, cv2.contourArea(hull))
                (_, _), rad = cv2.minEnclosingCircle(cnt)
                fill_c = area / (np.pi * rad * rad + 1e-6)        # circle ~0.8-0.95, square 0.64
                if (circ < c["paper_min_circ"] or solid < 0.85 or fill_c < 0.70
                        or not 0.7 <= bw / float(bh) <= 1.4):
                    self.rejected.append(((x1 + bx, y1 + by, bw, bh), "not round"))
                    continue
                # ring around the circle must be white paper (not the room, not a red shirt)
                r = max(6, int(0.25 * max(bw, bh)))
                blob = np.zeros(m.shape, np.uint8)
                cv2.drawContours(blob, [hull], -1, 255, -1)
                outer = cv2.dilate(blob, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1)))
                inner = cv2.dilate(blob, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
                ring = (outer > 0) & (inner == 0)
                if ring.sum() < 20:
                    continue
                # paper around a drawn circle is BRIGHTER than the circle and has little colour.
                # (a red ball / shirt in a room is brighter than what's around it -> rejected)
                # Paper must be colourless and not clearly DARKER than the circle. Light crayon (pink-red,
                # pale yellow) can be as bright as paper in the shade, so "a bit darker" is allowed.
                disc_v = float(np.median(v[blob > 0]))
                disc_s = float(np.median(s[blob > 0]))
                paper_here = lowsat & (s <= disc_s - 40) & (v >= max(c["paper_bg_min_v"] - 15, disc_v - 25))
                frac = float(paper_here[ring].mean())
                if frac < c["paper_bg_frac"]:
                    self.rejected.append(((x1 + bx, y1 + by, bw, bh), "not on white paper"))
                    continue
                out.append({"colour": colour, "box": (x1 + bx, y1 + by, bw, bh), "score": area})
        return out

    def model_lights(self, frame, dets):
        """Traffic lights found by a TRAINED model. Each is double-checked: the box must really contain
        that colour (so a mistake of the model alone can't stop the robot)."""
        c = self.cfg
        out = []
        if not dets:
            return out
        H, W = frame.shape[:2]
        hsv = None
        for n, conf, b in dets:
            col = next((k for k, names in COLOR_NAMES.items() if n in names), None)
            if col is None or conf < c["model_light_conf"]:
                continue
            x1, y1, x2, y2 = [int(round(v)) for v in b]
            x1, y1, x2, y2 = max(0, x1), max(0, y1), min(W, x2), min(H, y2)
            if x2 - x1 < 4 or y2 - y1 < 4:
                continue
            if hsv is None:
                hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            p = hsv[y1:y2, x1:x2]
            ok = (hue_mask(p[:, :, 0], c["hue"][col]) & (p[:, :, 1] >= 0.8 * c["paper_min_s"])
                  & (p[:, :, 2] >= 0.8 * c["paper_min_v"]))
            box = (x1, y1, x2 - x1, y2 - y1)
            if ok.mean() >= c["model_light_colour"]:
                out.append({"colour": col, "box": box, "score": conf * 1000, "src": "model"})
            else:
                self.rejected.append((box, f"model: {col}? colour doesn't match"))
        return out

    def update(self, frame, box=None, dets=None):
        mode = self.cfg.get("light_mode")
        if mode in ("paper", "model") or (dets and any(n in COLOR_NAMES[k] for n, _, _ in dets for k in COLOR_NAMES)):
            wb = white_balance(frame, self.cfg) if mode != "glow" else frame
            if mode == "paper":
                cands = self.candidates_paper(wb, box)
            elif mode == "glow":
                cands = self.candidates(frame, box)
            else:
                cands, self.rejected = [], []
            cands = cands + self.model_lights(wb, dets)
            colours = {d["colour"] for d in cands}
            # Several colours visible at once (whole drawing uncovered) -> safest = red wins.
            best = None
            for col in ("red", "yellow", "green"):
                if col in colours:
                    best = col
                    break
            self.history.append(best)
            counts = {k: sum(1 for x in self.history if x == k) for k in ("red", "yellow", "green")}
            top = max(counts, key=counts.get)
            if counts[top] >= self.cfg["light_votes"]:
                self.current = top
            elif self.current is not None and counts[self.current] < self.cfg["light_keep_votes"]:
                self.current = None
            return self.current, best, cands
        cands = self.candidates(frame, box)
        best = max(cands, key=lambda d: d["score"])["colour"] if cands else None
        self.history.append(best)
        counts = {k: sum(1 for x in self.history if x == k) for k in ("red", "yellow", "green")}
        top = max(counts, key=counts.get)
        if counts[top] >= self.cfg["light_votes"]:
            self.current = top                                    # newly confirmed colour
        elif self.current is not None and counts[self.current] < self.cfg["light_keep_votes"]:
            self.current = None                                   # gone for long enough
        return self.current, best, cands


# ======================================================================================
# LANES
# ======================================================================================
class LaneFinder:
    def __init__(self, cfg, tape, follow):
        self.cfg, self.tape, self.follow = cfg, tape, follow
        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        self.fit = {"L": None, "R": None, "C": None}
        self.lane_w = None
        self.mask = None

    def make_mask(self, roi):
        c = self.cfg
        hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2HSV)
        s = hsv[:, :, 1]
        v = self.clahe.apply(hsv[:, :, 2])
        floor = float(np.median(v))
        if self.tape == "white":
            m = (v >= max(c["white_min_v"], floor + c["white_delta"])) & (s <= c["white_max_s"])
        elif self.tape == "black":
            m = v <= min(c["black_max_v"], floor - c["black_delta"])
        else:   # calibrated colour
            lo, hi = c["tape_hsv"]
            m = cv2.inRange(hsv, np.array(lo), np.array(hi)) > 0
        m = m.astype(np.uint8) * 255
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        return m

    @staticmethod
    def runs(row):
        r = np.concatenate([[0], (row > 0).astype(np.int8), [0]])
        d = np.diff(r)
        starts, ends = np.where(d == 1)[0], np.where(d == -1)[0]
        return [((a + b) / 2.0, b - a) for a, b in zip(starts, ends)]

    @staticmethod
    def x_at(fit, y):
        return fit[0] * y + fit[1]

    def detect(self, frame):
        c = self.cfg
        H, W = frame.shape[:2]
        y0 = int(H * c["lane_top"])
        roi = frame[y0:]
        m = self.make_mask(roi)
        self.mask = m
        rh = m.shape[0]
        rows = np.linspace(rh - 4, int(rh * 0.1), c["lane_rows"]).astype(int)
        pts = {"L": [], "R": [], "C": []}
        tol = W * 0.10
        for y in rows:
            cands = [x for x, wd in self.runs(m[y]) if c["tape_min_px"] <= wd <= c["tape_max_frac"] * W]
            if not cands:
                continue
            if self.follow == "line":
                ref = self.x_at(self.fit["C"], y) if self.fit["C"] is not None else W / 2
                x = min(cands, key=lambda q: abs(q - ref))
                if self.fit["C"] is None or abs(x - ref) < tol * 1.5:
                    pts["C"].append((y, x))
                continue
            for side in ("L", "R"):
                if self.fit[side] is not None:                      # follow last frame's line
                    ref = self.x_at(self.fit[side], y)
                    x = min(cands, key=lambda q: abs(q - ref))
                    if abs(x - ref) < tol:
                        pts[side].append((y, x))
                else:                                               # fresh start: nearest to the middle
                    side_c = [q for q in cands if (q < W / 2 if side == "L" else q >= W / 2)]
                    if side_c:
                        x = max(side_c) if side == "L" else min(side_c)
                        pts[side].append((y, x))
        new_fit = {}
        for side, p in pts.items():
            if len(p) >= 3:
                ys, xs = np.array(p).T
                new_fit[side] = np.polyfit(ys, xs, 1)
            else:
                new_fit[side] = None
        # left and right must not cross / be too close
        if new_fit["L"] is not None and new_fit["R"] is not None:
            if self.x_at(new_fit["R"], rh - 4) - self.x_at(new_fit["L"], rh - 4) < W * 0.15:
                weaker = "L" if len(pts["L"]) < len(pts["R"]) else "R"
                new_fit[weaker] = None
        self.fit = new_fit

        near, far = rh - 4, int(rh * 0.35)
        def centre(y):
            if self.follow == "line":
                return self.x_at(new_fit["C"], y) if new_fit["C"] is not None else None
            L, R = new_fit["L"], new_fit["R"]
            if L is not None and R is not None:
                return (self.x_at(L, y) + self.x_at(R, y)) / 2
            half = (self.lane_w or {}).get(y)
            if half is None:
                half = W * 0.30
            if L is not None:
                return self.x_at(L, y) + half
            if R is not None:
                return self.x_at(R, y) - half
            return None
        if new_fit.get("L") is not None and new_fit.get("R") is not None:
            self.lane_w = {yy: (self.x_at(new_fit["R"], yy) - self.x_at(new_fit["L"], yy)) / 2 for yy in (near, far)}
        cn, cf = centre(near), centre(far)
        if cn is None:
            return None
        offset = (cn - W / 2) / (W / 2)
        heading = 0.0 if cf is None else (cf - cn) / (W / 2)
        n_pts = sum(len(p) for p in pts.values())
        return {"offset": float(np.clip(offset, -1.5, 1.5)), "heading": float(np.clip(heading, -1.5, 1.5)),
                "conf": min(1.0, n_pts / float(c["lane_rows"] * (1 if self.follow == "line" else 2))),
                "fits": new_fit, "y0": y0, "pts": pts, "cn": cn, "cf": cf, "near": near, "far": far}


class TrackFinder:
    """--tape track: follows the competition road - a BLACK road with a BLUE centre line on a WHITE mat.
    The blue line is used first; where it can't be seen, the middle of the dark road is used.
    The road is followed slice by slice from the bottom of the picture upwards, and every point must be close
    to the one below it - so a DIFFERENT part of the track that is visible further away (the track winds
    back on itself) is never followed by mistake."""

    def __init__(self, cfg):
        self.cfg, self.mask, self.prev_x = cfg, None, None
        self.miss_n, self.reject_n = 0, 0
        self.lane_gap = None
        self.tilt_est = None                                      # camera tilt measured from the white lines
        self.n_est, self.base_tilt = 0, float(cfg["cam_tilt_deg"])
        self.k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        self.white_road = cfg.get("track_style", "black_road") == "white_road"
        self.line_max = cfg["line_max_mm"] if self.white_road else cfg["white_max_mm"]
        self.gap0 = cfg["road_mm_white"] if self.white_road else cfg["track_lane_mm"]

    def to_floor(self, u, v, W, H):
        """Picture point -> floor position (forward, left) in mm from the middle of the robot."""
        c = self.cfg
        f = (W / 2.0) / np.tan(np.radians(c["cam_hfov_deg"] / 2.0))
        xc, yc = (np.asarray(u, float) - W / 2.0) / f, (np.asarray(v, float) - H / 2.0) / f
        th = np.radians(c["cam_tilt_deg"])
        d_up = -yc * np.cos(th) - np.sin(th)
        d_fw = -yc * np.sin(th) + np.cos(th)
        t = np.where(d_up < -1e-4, -c["cam_height_mm"] / np.minimum(d_up, -1e-4), np.nan)
        return c["cam_ahead_mm"] + t * d_fw, t * (-xc)

    x_at = staticmethod(lambda fit, y: fit[0] * y + fit[1])

    @staticmethod
    def runs(col_ok):
        """[(start, end)] of consecutive True columns."""
        d = np.diff(np.r_[0, col_ok.astype(np.int8), 0])
        return list(zip(np.where(d == 1)[0], np.where(d == -1)[0]))

    def estimate_tilt(self, W, H):
        """On a STRAIGHT piece of road the two white lines meet far away at the horizon. Where that point is
        in the picture tells how far the camera looks down. Shown on screen as 'cam tilt ~ X deg'."""
        if len(self.lr_marks) < 6:
            return
        a = np.array(self.lr_marks, float)
        fl, fr = np.polyfit(a[:, 2], a[:, 0], 1, full=True), np.polyfit(a[:, 2], a[:, 1], 1, full=True)
        (al, bl), (ar, br) = fl[0], fr[0]
        res = max(float(np.sqrt(fl[1][0] / len(a))) if len(fl[1]) else 0.0,
                  float(np.sqrt(fr[1][0] / len(a))) if len(fr[1]) else 0.0)
        if res > 0.006 * W or abs(al - ar) < 0.05 or abs(al + ar) > 0.6:   # curved / not straight ahead
            return
        y_v = (br - bl) / (al - ar)                                # where the two lines meet
        f = (W / 2.0) / np.tan(np.radians(self.cfg["cam_hfov_deg"] / 2.0))
        t = float(np.degrees(np.arctan((H / 2.0 - y_v) / f)))
        if 5 < t < 60:
            self.tilt_est = t if self.tilt_est is None else 0.9 * self.tilt_est + 0.1 * t
            self.n_est += 1
            if self.cfg.get("auto_tilt") and self.n_est >= 10:     # enough straight road seen: use the measured angle
                lo, hi = self.base_tilt - 12, self.base_tilt + 12
                self.cfg["cam_tilt_deg"] = float(np.clip(self.tilt_est, lo, hi))

    def white_centre(self, white, dcols, ya, yb, v_img, W, H, guess, tol, bcent=(), onroad=None):
        """Middle of the lane from the two WHITE edge lines in one slice. Returns (x, kind) or (None, None).
        A white line is a thin bright stripe with dark (black) on both sides. Two lines the right distance
        apart on the floor = the lane; its middle is followed. With only one line visible, the middle is
        half a lane width beside it (on the side that continues the road from the slice below)."""
        c = self.cfg
        wcols = (white[ya:yb] > 0).mean(0) > 0.4
        runs, merged = self.runs(wcols), []
        for a, b in runs:                                         # one line split in two by a dark speck: join it
            if merged and a - merged[-1][1] < 0.012 * W:
                merged[-1] = (merged[-1][0], b)
            else:
                merged.append((a, b))
        xs = []
        if merged:                                                # a lane line is THIN on the floor (~1 cm). A white
            ab = np.array(merged, float)                          # strip of mat between two roads is much wider
            _, La = self.to_floor(ab[:, 0], np.full(len(ab), float(v_img)), W, H)
            _, Lb = self.to_floor(ab[:, 1], np.full(len(ab), float(v_img)), W, H)
            wmm = np.abs(La - Lb)
            merged = [m for m, w_ in zip(merged, wmm) if np.isfinite(w_) and w_ <= self.line_max]
        for a, b in merged:
            if not 2 <= b - a <= 0.10 * W:
                continue
            m = max(4, int(1.2 * (b - a)))
            if dcols[max(0, a - m):a].any() and dcols[b:b + m].any():
                xs.append((a + b) / 2.0)
        if not xs:
            return None, None
        if self.white_road and len(xs) >= 4:
            return None, "zebra"                                  # zebra crossing: many short bars - skip this slice
        xs = np.array(xs)
        def on_road(xm):                                          # the middle of OUR lane is black road (or the
            if onroad is None:                                    # blue line) - never white mat
                return True
            i0, i1 = int(max(0, xm - 0.01 * W)), int(min(W, xm + 0.01 * W + 1))
            return i1 > i0 and onroad[i0:i1].mean() > 0.5
        _, L = self.to_floor(xs, np.full(len(xs), float(v_img)), W, H)
        gap = self.lane_gap if self.lane_gap else self.gap0
        best, best_score = None, None
        lined = self.white_road
        for i in range(len(xs)):                                   # pairs of lines = the lane
            for j in range(i + 1, len(xs)):
                sep = abs(L[i] - L[j])
                lo_mm, hi_mm = (0.7 * gap, 1.4 * gap) if self.lane_gap else (0.4 * gap, 2.0 * gap)   # wide until learned
                if np.isfinite(sep) and lo_mm <= sep <= hi_mm:
                    xm = (xs[i] + xs[j]) / 2.0
                    # a glare spot on the black road also looks like a white stripe: if there is a centre line,
                    # the middle of a real lane is ON it
                    if bcent and min(abs(xm - b) for b in bcent) > 0.4 * abs(xs[j] - xs[i]):
                        continue
                    if not on_road(xm):
                        continue
                    if abs(xm - guess) > tol:
                        continue
                    # black-line mat: the road and the mat between two roads look the same (white), so the
                    # pair whose width fits the learned road width best wins (and the one nearest the guess)
                    score = abs(xm - guess) / max(tol, 1.0) + (abs(sep - gap) / gap if lined else 0.0)
                    if best is None or score < best_score:
                        best, best_score = (xm, sep, xs[i], xs[j]), score
        if best is not None:
            self.lane_gap = 0.8 * gap + 0.2 * best[1]              # learn the real lane width
            self.marks += [(best[2], v_img), (best[3], v_img)]
            self.lr_marks.append((min(best[2], best[3]), max(best[2], best[3]), v_img))
            return best[0], "white2"
        # only one line: the middle is half a lane beside it
        _, L2 = self.to_floor(xs + 10.0, np.full(len(xs), float(v_img)), W, H)
        opts = []
        for x1, l1, l2 in zip(xs, L, L2):
            if not (np.isfinite(l1) and np.isfinite(l2)) or abs(l1 - l2) < 1e-6:
                continue
            px_per_mm = 10.0 / abs(l1 - l2)
            for sgn in (-1, 1):
                opts.append(x1 + sgn * 0.5 * gap * px_per_mm)
        opts = [o for o in opts if abs(o - guess) <= tol and 0 <= o < W and on_road(o)]
        if not opts:
            return None, None
        xo = min(opts, key=lambda o: abs(o - guess))
        near = xs[np.argmin(np.abs(xs - xo))]
        self.marks.append((near, v_img))
        return xo, "white1"

    def detect(self, frame):
        c = self.cfg
        H, W = frame.shape[:2]
        y0 = int(H * c["track_top"])
        self.marks = []                                           # white line points used (for the picture)
        self.lr_marks = []                                        # (left x, right x, y) of white line pairs
        roi = frame[y0:]
        hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2HSV)
        s, v = hsv[:, :, 1], hsv[:, :, 2]
        lo, hi = c["blue_hsv"]
        # a calibration click on one spot can be too strict (glare makes blue paler): never stricter than this
        lo = [lo[0], min(lo[1], 90), min(lo[2], 60)]
        blue = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        blue = cv2.morphologyEx(blue, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        mat_v = float(np.percentile(v, 85))                       # brightness of the white mat (adapts to light)
        dark = ((v < min(c["road_max_v"], mat_v * c["road_rel_v"])) & (s < 150)).astype(np.uint8) * 255
        # white lane lines: bright and colourless (the white edge lines of the road)
        white = ((v > max(120, mat_v * c["white_rel_v"])) & (s < 70)).astype(np.uint8) * 255
        road = cv2.morphologyEx(cv2.bitwise_or(dark, blue), cv2.MORPH_CLOSE, self.k5)
        # the whole road incl. its thin white edge lines as ONE strip (so the black border outside the
        # white line is never taken for the road)
        road_w = cv2.morphologyEx(road, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (max(9, W // 40), 1)))
        self.mask = np.maximum(blue, road // 2)                   # debug view: blue line white, road grey
        if self.white_road:
            # NEW mat: the "lines" are the thin BLACK stripes, the road between them is white mat like
            # everything around it. Same method as before with the colours swapped: a line must have
            # bright mat on both sides; there is no blue line and no dark road to fall back on.
            matm = ((v > mat_v * 0.72) & (s < 90)).astype(np.uint8) * 255
            white = ((v < min(150, mat_v * c["line_rel_v"])) & (s < 140)).astype(np.uint8) * 255
            white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
            dark = matm                                           # "both sides of a line" = white mat
            blue = np.zeros_like(white)
            road = np.zeros_like(white)                           # no road-area fallback on this mat
            road_w = road
            self.mask = white
        rh = roi.shape[0]
        n = c["track_bands"]
        bh = max(2, rh // n)
        jump = c["track_jump"] * W
        pts, src = [], []
        ref = W / 2.0 if self.prev_x is None else self.prev_x
        slope, misses, exit_side = 0.0, 0, 0
        for i in range(n):
            yb = rh - i * bh
            ya = max(0, yb - bh)
            if yb - ya < 2:
                break
            yc = (ya + yb) / 2.0
            guess = ref + slope
            tol = ((0.35 if self.prev_x is None else 0.25) * W) if not pts else jump   # first slice: a bit more freedom
            x, kind = None, None
            bcols = (blue[ya:yb] > 0).mean(0) > 0.3
            dcols = (dark[ya:yb] > 0).mean(0) > 0.4
            single, zebra = None, False
            bcent = [(a + b) / 2.0 for a, b in self.runs(bcols) if 2 <= b - a <= 0.25 * W]
            if c["track_follow"] == "white":
                x, kind = self.white_centre(white, dcols, ya, yb, yc + y0, W, H, guess, tol, bcent,
                                            None if self.white_road else
                                            dcols | bcols | ((road[ya:yb] > 0).mean(0) > 0.4))
                if kind == "zebra":
                    zebra, x, kind = True, None, None
                if kind == "white1" and c["track_blue_over_single"]:   # one line only = an estimate; the blue
                    single, x, kind = x, None, None               # centre line (if there is one) can be more exact
            cand = []
            for a, b in self.runs(bcols):
                if not 2 <= b - a <= 0.25 * W:
                    continue
                m = max(4, int(1.5 * (b - a)))                    # the blue line has black road on BOTH sides
                if dcols[max(0, a - m):a].any() and dcols[b:b + m].any():
                    cand.append(((a + b) / 2.0, b - a))
            if cand and x is None:
                xc, _ = min(cand, key=lambda q: abs(q[0] - guess))
                if abs(xc - guess) <= tol:
                    x, kind = xc, "blue"
            if x is None and single is not None:
                x, kind = single, "white1"
            if x is None:                                         # no blue: middle of the dark road
                rcols = (road_w[ya:yb] > 0).mean(0) > 0.5
                cand = [(a, b) for a, b in self.runs(rcols) if b - a >= 0.06 * W]
                # a dark area much WIDER than the road on the floor is not the road (the floor / carpet
                # beyond the mat edge, a shadow): the road with its edge lines is only ~14-20 cm wide
                if cand:
                    _, La = self.to_floor(np.array([float(q[0]) for q in cand]), np.full(len(cand), yc + y0), W, H)
                    _, Lb = self.to_floor(np.array([float(q[1]) for q in cand]), np.full(len(cand), yc + y0), W, H)
                    wid = np.abs(La - Lb)
                    cand = [q for q, w_mm in zip(cand, wid) if np.isfinite(w_mm) and w_mm <= c["road_max_w_mm"]]
                if cand:
                    a, b = min(cand, key=lambda q: abs((q[0] + q[1]) / 2.0 - guess))
                    xc = (a + b) / 2.0
                    if abs(xc - guess) <= tol * 1.3:
                        x, kind = xc, "road"
                        if a <= 1 and b < W * 0.6:
                            exit_side = -1                        # road runs out of the picture on the left
                        elif b >= W - 1 and a > W * 0.4:
                            exit_side = 1
            if x is None and zebra:
                continue                                          # over the zebra crossing: look further up
            if x is None:
                misses += 1
                # white road: right under the camera the road can be WIDER than the picture (both black
                # lines outside it) -> keep looking further up until the lines come into view
                if misses > 2 and (pts or not self.white_road or i > n * 0.6):
                    break
                continue
            misses = 0
            if len(pts) >= 2:                                     # the road bends one way; if the chain suddenly
                dx = x - pts[-1][1]                               # swings BACK the other way, it has jumped onto
                if slope * dx < 0 and abs(dx) > c["track_swing"] * W and abs(slope) > 0.015 * W:   # another part of the track
                    break
            if pts:
                slope = 0.6 * slope + 0.4 * (x - pts[-1][1])
            pts.append((yc, x))
            src.append(kind)
            ref = x
        self.estimate_tilt(W, H)
        if len(pts) < 2:
            self.miss_n += 1
            if self.miss_n > c["track_keep_frames"]:              # remember where our road was for a while
                self.prev_x = None
            return None
        # the road under the robot can't jump sideways from one picture to the next: if it does, the chain
        # has locked onto a NEIGHBOURING part of the track (where two roads run close together) -> ignore it
        if (self.prev_x is not None and abs(pts[0][1] - self.prev_x) > c["track_frame_jump"] * W
                and self.reject_n < c["track_keep_frames"]):
            self.reject_n += 1
            self.miss_n += 1
            return None
        self.miss_n, self.reject_n = 0, 0
        self.prev_x = pts[0][1]
        if pts[-1][1] < 0.08 * W:                                 # chain ends at a side edge -> sharp curve
            exit_side = -1
        elif pts[-1][1] > 0.92 * W:
            exit_side = 1
        elif len(pts) <= 4 and abs(pts[-1][1] - W / 2) > 0.3 * W:  # only a short piece seen, far to one side
            exit_side = 1 if pts[-1][1] > W / 2 else -1
        ys, xs = np.array(pts).T
        fit = np.polyfit(ys, xs, 1)
        # road points on the floor (mm, robot frame) -> curve L(F) = a + b F + c F^2, evaluated at the robot
        Fm, Lm = self.to_floor(xs, ys + y0, W, H)
        ok = np.isfinite(Fm) & (Fm < 900)
        if ok.any():
            ok &= Fm <= np.nanmin(np.where(ok, Fm, np.inf)) + self.cfg["track_fit_mm"]   # only the nearest part
        geo = None
        if ok.sum() >= 3:
            Fm, Lm = Fm[ok], Lm[ok]
            w = 1.0 / (1.0 + (Fm - Fm.min()) / 250.0)                 # near points count more
            deg = 2 if len(Fm) >= 4 and (Fm.max() - Fm.min()) > 80 else 1
            cf_ = np.polyfit(Fm, Lm, deg, w=w)
            a_, b_ = np.polyval(cf_, 0.0), np.polyval(np.polyder(cf_), 0.0)
            c2 = cf_[0] if deg == 2 else 0.0
            curv = 2 * c2 / (1 + b_ * b_) ** 1.5
            geo = {"y": float(a_), "psi": float(np.arctan(b_)), "curv": float(np.clip(curv, -0.02, 0.02)),
                   "F": Fm.tolist(), "L": Lm.tolist()}
        ai = min(len(pts) - 1, c["track_aim_band"])
        cn, cf = pts[0][1], pts[ai][1]
        return {"offset": float(np.clip((cn - W / 2) / (W / 2), -1.5, 1.5)),
                "heading": float(np.clip((cf - cn) / (W / 2), -1.5, 1.5)),
                "conf": len(pts) / float(n), "fits": {"C": fit}, "y0": y0, "pts": {"C": pts},
                "aim": float(np.clip((cf - W / 2) / (W / 2), -1.5, 1.5)),
                "cn": cn, "cf": cf, "near": int(pts[0][0]), "far": int(pts[ai][0]),
                "exit": exit_side, "blue_frac": src.count("blue") / float(len(src)), "geo": geo,
                "chain": [(int(x), int(y) + y0) for y, x in pts],
                "marks": [(int(x), int(y)) for x, y in self.marks]}


# ======================================================================================
# OBJECT DETECTOR (YOLO) - own thread
# ======================================================================================
class Detector:
    def __init__(self, model_path, cfg, camera=None):
        self.cfg, self.model, self.camera, self.has_lights = cfg, None, camera, False
        self.result, self.stamp, self.lock, self.running = [], 0.0, threading.Lock(), True
        self.fps = 0.0
        if model_path == "none":
            print("Object detector OFF (--model none): no person/figure or stop-sign detection")
            return
        model_path = fast_model(model_path, cfg)
        try:
            from ultralytics import YOLO
            try:
                import torch
                torch.set_num_threads(max(1, (os.cpu_count() or 4) // 2))   # leave half the CPU for camera + window
            except Exception:
                pass
            self.model = YOLO(model_path, task="detect")
            self.model(np.zeros((cfg["height"], cfg["width"], 3), np.uint8), imgsz=cfg["yolo_size"], verbose=False)
            names = [n.lower() for n in self.model.names.values()]
            self.has_lights = any(n in COLOR_NAMES[c] for n in names for c in COLOR_NAMES)
            print("Object detector ready:", model_path, "classes:", names[:12], "...")
        except Exception as e:
            print("!! Object detector NOT available (", e, ")")
            print("!! The robot will NOT stop for the dog. Install: " +
                  ("bash 0_INSTALL_PI.sh" if ON_PI else "py -3.12 -m pip install ultralytics"))
            self.model = None
        if self.model is not None and camera is not None:
            threading.Thread(target=self._loop, daemon=True).start()

    def run(self, frame):
        if self.model is None:
            return []
        r = self.model(frame, imgsz=self.cfg["yolo_size"], conf=self.cfg["yolo_conf"], verbose=False)[0]
        H, W = frame.shape[:2]
        out = []
        for b in r.boxes:
            name, conf, box = self.model.names[int(b.cls)].lower(), float(b.conf), b.xyxy[0].tolist()
            if name in ("dog", "person", "figure") and conf < self.cfg["dog_conf"]:
                continue                                  # the dog must be really sure (patterned cloth fooled it)
            if (box[2] - box[0]) > self.cfg["max_box_w"] * W and (box[3] - box[1]) > 0.7 * H:
                continue                                  # a box over almost the whole picture is not an object
            out.append((name, conf, box))
        return out

    def _loop(self):
        grab = getattr(self.camera, "read_full", self.camera.read)
        pw = self.cfg.get("proc_width", 640)
        while self.running:
            frame, _ = grab()
            if frame is None:
                time.sleep(0.01)
                continue
            t = time.time()
            res = self.run(frame)
            rest = 1.0 / self.cfg.get("det_max_rate", 12) - (time.time() - t)
            if rest > 0:
                time.sleep(rest)                     # 12 checks per second is plenty; keeps the laptop responsive
            sc = pw / float(frame.shape[1]) if frame.shape[1] > pw else 1.0
            res = [(n, c, [v * sc for v in b]) for n, c, b in res]
            with self.lock:
                self.result, self.stamp = res, time.time()
            self.fps = 0.8 * self.fps + 0.2 / max(1e-3, time.time() - t)

    def latest(self):
        with self.lock:
            if time.time() - self.stamp > 1.5:       # too old -> don't trust it
                return [], False
            return list(self.result), True


def fast_model(model_path, cfg):
    """On the Pi: use the sped-up copy of the model (best_ncnn_model folder, made by 0_INSTALL_PI.sh /
    SPEED_UP_MODEL.sh) when it is newer than best.pt. Its picture size is fixed -> yolo_size follows it."""
    if not model_path.endswith(".pt"):
        return model_path
    ncnn = model_path[:-3] + "_ncnn_model"
    if not os.path.isdir(ncnn):
        if ON_PI:
            print("(tip: bash SPEED_UP_MODEL.sh makes the detector ~3x faster on the Pi)")
        return model_path
    if os.path.exists(model_path) and os.path.getmtime(model_path) > os.path.getmtime(ncnn) + 60:
        print("!! best.pt is NEWER than the fast copy - run  bash SPEED_UP_MODEL.sh  again. Using best.pt for now.")
        return model_path
    try:
        meta = open(os.path.join(ncnn, "metadata.yaml")).read()
        import re
        m = re.search(r"imgsz:\s*\n?\s*-?\s*\[?\s*(\d+)", meta)
        if m:
            cfg["yolo_size"] = int(m.group(1))
    except Exception:
        pass
    print(f"Fast detector: {os.path.basename(ncnn)} (picture size {cfg['yolo_size']})")
    return ncnn


class Vote:
    """True when something was seen in at least `need` of the last `n` frames."""

    def __init__(self, n, need):
        self.h, self.need = deque(maxlen=n), need

    def update(self, x):
        self.h.append(bool(x))
        return sum(self.h) >= self.need


# ======================================================================================
# ROBOT LINK (USB serial to the Arduino)
# ======================================================================================
class LinuxSerial:
    """Raspberry Pi / Linux: talk to the Arduino the same way as `stty` + `cat` (which works on the Pi),
    without pyserial changing the port settings (on the new Pi OS that sometimes leaves the Arduino's
    USB chip at the wrong speed -> only garbage arrives)."""

    def __init__(self, port, timeout=0, dtr=True):
        import fcntl, termios
        self._fcntl, self._termios = fcntl, termios
        self.port, self.timeout = port, timeout
        self.dtr = dtr                       # True = like the laptop and like `cat` (both are known to work)
        self.fd = None
        self.open()

    def open(self):
        import struct
        import subprocess
        full = ["115200", "cs8", "-cstopb", "-parenb", "raw", "-echo", "-crtscts", "clocal", "cread", "-hupcl"]
        for args in (full, ["115200", "raw", "-echo"]):     # second try: only what is really needed
            res = subprocess.run(["stty", "-F", self.port] + args, timeout=5,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            if res.returncode == 0:
                break
        else:
            raise OSError(res.stderr.decode(errors="replace").strip() or f"cannot open {self.port}")
        self.fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:                                                 # no second program may open the port while we use it
            self._fcntl.ioctl(self.fd, self._termios.TIOCEXCL)
        except Exception:
            pass
        try:
            how = self._termios.TIOCMBIS if self.dtr else self._termios.TIOCMBIC
            self._fcntl.ioctl(self.fd, how, struct.pack("I", 0x002 | 0x004))      # DTR | RTS
        except Exception:
            pass

    def fileno(self):
        return self.fd

    @property
    def in_waiting(self):
        import struct
        buf = self._fcntl.ioctl(self.fd, self._termios.TIOCINQ, struct.pack("I", 0))
        return struct.unpack("I", buf)[0]

    def read(self, n=1):
        if n <= 0:
            if not self.timeout:
                return b""
            n = 1
        if self.timeout:
            import select
            r, _, _ = select.select([self.fd], [], [], self.timeout)
            if not r:
                return b""
        try:
            return os.read(self.fd, n)
        except BlockingIOError:
            return b""

    def write(self, data):
        try:
            return os.write(self.fd, data)
        except BlockingIOError:
            return 0

    def flush(self):
        try:
            self._termios.tcdrain(self.fd)
        except Exception:
            pass

    def reset_input_buffer(self):
        self._termios.tcflush(self.fd, self._termios.TCIFLUSH)

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except Exception:
                pass
            self.fd = None

    def reopen(self, dtr=None):
        self.close()
        if dtr is not None:
            self.dtr = dtr
        time.sleep(0.2)
        self.open()


def open_arduino(port, timeout=0, write_timeout=None, check=True, dtr=True):
    """Open the Arduino's USB port at 115200 baud. Windows: pyserial. Pi / Linux: LinuxSerial (stty way).
    The first bytes are checked: garbage (wrong speed) -> open again."""
    if not sys.platform.startswith("linux"):
        return serial.Serial(port, 115200, timeout=timeout, write_timeout=write_timeout)
    try:
        s = LinuxSerial(port, timeout, dtr)
    except Exception as e:
        msg = str(getattr(e, "stderr", b"") or e)
        if "Permission" in msg or "denied" in msg.lower():
            raise PermissionError(f"Permission denied: {port}")
        if "busy" in msg.lower():
            raise OSError(f"{port} is busy")
        raise
    if not check:
        return s
    for attempt in range(3):
        got, t0 = b"", time.time()
        while time.time() - t0 < 3.5 and len(got) < 80:
            n = s.in_waiting
            if n:
                got += s.read(n)
            time.sleep(0.02)
        if len(got) < 20:
            break                                   # quiet (still starting / old code): nothing to judge
        good = sum(1 for b in got if 32 <= b < 127 or b in (10, 13))
        if good >= 0.8 * len(got):
            break                                   # readable -> speed is right
        print("(Arduino link: wrong speed, opening again ...)")
        s.reopen()
    return s


def find_arduino_port(port_arg=None):
    """The Arduino's port: the one given (COM5, /dev/ttyUSB0), or found by itself ("auto" / nothing)."""
    if port_arg and str(port_arg).lower() != "auto":
        return port_arg
    if serial is None:
        return None
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        txt = f"{p.description} {p.manufacturer} {p.hwid}".lower()
        if any(k in txt for k in ("arduino", "ch340", "ch341", "usb serial", "usb-serial", "wch", "2341:", "1a86:")):
            return p.device
    for p in ports:                                       # Pi / Linux: the Uno is ttyUSB0 (CH340) or ttyACM0
        if "ttyusb" in p.device.lower() or "ttyacm" in p.device.lower():
            return p.device
    return None


class Robot:
    def __init__(self, port, dry):
        self.port_arg, self.dry, self.ser, self.last_try, self.last_send = port, dry, None, 0.0, 0.0
        self.dist, self.dist_t, self.rx = None, 0.0, b""
        self.gyro, self.gyro_t = None, 0.0              # MPU-6050: heading / turning speed / tilt
        self.guard, self.guard_mm, self.guard_sent = False, 80, None
        self.connecting = False
        self.rx_t, self.got_data, self.silent_count, self.dtr = 0.0, False, 0, True    # "Arduino went quiet" check
        self.status = "dry run (no Arduino)" if dry else "connecting..."
        if not dry and serial is None:
            sys.exit("pyserial missing:  py -3.12 -m pip install pyserial")
        self.connect()

    def find_port(self):
        return find_arduino_port(self.port_arg)

    def connect_background(self):
        """Reconnect WITHOUT freezing the video window (opening the port takes ~2 s)."""
        if self.connecting:
            return
        self.connecting = True
        self.last_try = time.time()

        def work():
            try:
                self.connect()
            finally:
                self.connecting = False
        threading.Thread(target=work, daemon=True).start()

    def connect(self):
        if self.dry:
            return
        self.last_try = time.time()
        port = self.find_port()
        if port is None:
            self.status = "Arduino NOT found - plug its USB cable in" + ("" if ON_PI else " or use --port COMx")
            return
        try:
            ser = open_arduino(port, timeout=0, write_timeout=0.2, dtr=self.dtr)   # also fixes the Pi's speed problem
            ser.reset_input_buffer()
            self.rx, self.rx_t, self.got_data = b"", time.time(), False
            self.ser = ser                          # last: from now on send() uses it
            self.status = f"Arduino on {port}"
            self.guard_sent = None                  # tell the (restarted) Arduino the guard distance again
            print(self.status)
        except Exception as e:
            self.ser = None
            msg = str(e)
            if "Access is denied" in msg or "busy" in msg.lower():
                self.status = f"{port} busy - close the Arduino IDE / Serial Monitor / other robot window"
            elif "Permission denied" in msg or "PermissionError" in msg:
                self.status = f"{port}: no permission - run 0_INSTALL_PI.sh once, then restart the Pi"
            elif "FileNotFound" in msg or "could not open port" in msg or "configure port" in msg:
                self.status = f"Arduino gone from USB ({port}) - cable loose or SHORT CIRCUIT (bare wires touching?)"
            else:
                self.status = f"cannot open {port}: {msg[:60]}"
            print(self.status)

    def check_silence(self, now):
        """The Arduino reports 10x per second. Nothing at all for 2 s (6 s while it starts) although the USB
        port is still open = the link hangs -> close it and connect again (trying DTR on / off in turn)."""
        limit = 2.0 if self.got_data else 6.0
        if now - self.rx_t < limit:
            return False
        self.silent_count += 1
        self.dtr = not self.dtr
        self.status = f"Arduino went QUIET ({self.silent_count}x) - connecting again"
        print(time.strftime("%H:%M:%S"), self.status)
        if self.silent_count == 1 and sys.platform.startswith("linux"):
            print("   -> happens again and again? run  bash PI_LINK_TEST.sh  and send link_report.txt")
        ser, self.ser = self.ser, None
        try:
            ser.close()
        except Exception:
            pass
        self.connect_background()
        return True

    def send(self, l, r, force=False):
        if self.dry:
            return
        now = time.time()
        if self.ser is None:
            if now - self.last_try > 2.0:
                self.connect_background()
            return
        if not force and now - self.last_send < 0.05:     # 20 commands per second
            return
        try:
            self.ser.write(f"M {int(l)} {int(r)}\n".encode())
            if self.ser.in_waiting:
                self.rx_t, self.got_data = now, True
                self.rx = (self.rx + self.ser.read(self.ser.in_waiting))[-512:]
                *lines, self.rx = self.rx.split(b"\n")
                for ln in lines:                       # "D 312 0" = 312 mm, crash guard not braking
                    p = ln.strip().split()
                    if len(p) in (2, 3) and p[0] == b"D" and p[1].lstrip(b"-").isdigit():
                        d = int(p[1])
                        if d <= 0 and (self.dist or 0) > 0:
                            print("(distance sensor not answering - camera drives as normal)")
                        self.dist, self.dist_t = d, now
                        g = len(p) == 3 and p[2] == b"1"
                        if g and not self.guard:
                            print(time.strftime("%H:%M:%S"), "(Arduino crash guard braked - something touching distance)")
                        self.guard = g
                    elif len(p) == 4 and p[0] == b"I" and all(x.lstrip(b"-").isdigit() for x in p[1:]):
                        # "I 123 -45 3" = heading +12.3 deg (left), turning -4.5 deg/s, tilt 3 deg
                        self.gyro = {"heading": int(p[1]) / 10.0, "rate": int(p[2]) / 10.0, "tilt": int(p[3])}
                        self.gyro_t = now
                    elif ln.strip():
                        print("Arduino says:", ln.strip().decode(errors="replace"))
            self.last_send = now
            if self.check_silence(now):
                return
        except Exception as e:
            print("USB link lost:", e)
            print("   -> the Arduino stopped answering. Usual causes: USB cable loose, or bare wires touching")
            print("      (sensor wires!) so the Arduino restarts / the laptop switches the USB port off.")
            self.status = "USB link lost - reconnecting"
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def distance(self):
        """Last distance from the Arduino's sensor in mm (None = no sensor / too old)."""
        if self.dist is None or self.dist <= 0 or time.time() - self.dist_t > 1.0:
            return None                         # -1 = sensor not answering -> ignore it (camera still works)
        return self.dist

    def imu(self):
        """Newest gyro values {heading, rate, tilt} or None (no MPU-6050 / old Arduino code / too old)."""
        if self.gyro is None or time.time() - self.gyro_t > 0.6:
            return None
        return self.gyro

    def zero_heading(self):
        if self.ser is not None:
            try:
                self.ser.write(b"Z\n")
            except Exception:
                pass

    def guard_active(self):
        """True while the Arduino's crash guard is braking (fresh info only)."""
        return self.guard and time.time() - self.dist_t < 1.0

    def set_guard(self, mm):
        self.guard_mm = int(mm)                 # sent with the next command

    def stop(self):
        if self.ser is not None:
            try:
                self.ser.write(b"S\n")
                time.sleep(0.05)
                self.ser.close()
            except Exception:
                pass


# ======================================================================================
# BRAIN
# ======================================================================================
def angle_diff(a, b):
    """a - b in degrees, always between -180 and +180."""
    return (a - b + 180.0) % 360.0 - 180.0


class Brain:
    def __init__(self, cfg, tape):
        self.cfg, self.tape = cfg, tape
        self.person = Vote(cfg["obj_window"], cfg["obj_votes"])
        self.stop_seen = Vote(cfg["obj_window"], cfg["obj_votes"])
        self.stop_until, self.stop_ignore_until = 0.0, 0.0
        self.lane_seen, self.prev_err, self.prev_t, self.steer = time.time(), 0.0, time.time(), 0.0
        self.l, self.r = 0.0, 0.0
        self.exit_side = 0
        self.imu, self.tipped = None, False             # gyro (MPU-6050) values from the Arduino
        self.search_h0, self.hold_h = None, None        # heading when the road search / the "hold" began

    def in_path(self, box, W, H, name="person"):
        x1, y1, x2, y2 = box
        lo, hi = W * (1 - self.cfg["path_width"]) / 2, W * (1 + self.cfg["path_width"]) / 2
        min_h = self.cfg["person_min_h"] if name in ("person", "pedestrian") else self.cfg["figure_min_h"]
        return (y2 - y1) >= min_h * H and x2 > lo and x1 < hi

    def gyro_ok(self):
        return self.cfg.get("use_gyro", True) and self.imu is not None

    def decide(self, frame_shape, dets, light, lane, now, imu=None):
        H, W = frame_shape[:2]
        c = self.cfg
        self.imu = imu
        if self.gyro_ok():                                  # tipped over / picked up -> wheels off
            tilt = self.imu["tilt"]
            if tilt > c["tip_stop_deg"]:
                self.tipped = True
            elif tilt < c["tip_ok_deg"]:
                self.tipped = False
            if self.tipped:
                self.lane_seen = now                         # don't count this as "road lost"
                return 0, 0, f"STOP: robot tipped over / lifted ({tilt} deg)"
        person = any(n in PERSON_NAMES and self.in_path(b, W, H, n) for n, _, b in dets)
        stop_sign = any(n in STOP_NAMES and (b[3] - b[1]) >= 0.08 * H for n, _, b in dets)
        if self.person.update(person):
            return 0, 0, "STOP: dog / figure ahead"
        if light == "red":
            return 0, 0, "STOP: red light"
        if self.stop_seen.update(stop_sign) and now > self.stop_ignore_until:
            self.stop_until = now + c["stop_sign_wait"]
            self.stop_ignore_until = self.stop_until + c["stop_sign_ignore"]
        if now < self.stop_until:
            return 0, 0, f"STOP sign ({self.stop_until - now:.1f} s)"
        speed = c["slow_speed"] if light == "yellow" else c["base_speed"]
        why = "SLOW: yellow light" if light == "yellow" else ("GO: green light" if light == "green" else "GO")

        if self.tape == "none":
            return speed, speed, why + " - straight"
        if self.tape == "track":
            return self.decide_track(speed, why, lane, now)
        if lane is None or lane["conf"] < 0.25:
            if now - self.lane_seen > c["lane_lost_stop"]:
                self.steer = 0.0
                return 0, 0, "STOP: lane lost"
            err, why = self.prev_err, why + " - lane unclear, holding"
        else:
            self.lane_seen = now
            err = lane["offset"] + c["k_heading"] * lane["heading"]
        dt = max(1e-3, now - self.prev_t)
        d = (err - self.prev_err) / dt
        self.prev_err, self.prev_t = err, now
        target = c["kp"] * err + c["kd"] * d
        self.steer = 0.6 * self.steer + 0.4 * float(np.clip(target, -1.2, 1.2))
        v = speed * (1 - c["curve_slowdown"] * min(1.0, abs(self.steer)))
        v = max(c["min_speed"], v)
        tg = c["turn_gain"] * self.steer
        return v + tg, v - tg, f"{why}  steer {self.steer:+.2f}"

    def decide_track(self, speed, why, lane, now):
        """Follow the competition road (TrackFinder)."""
        c = self.cfg
        if lane is None or lane["conf"] < c["track_min_conf"]:
            lost = now - self.lane_seen
            gyro = self.gyro_ok()
            if self.exit_side and lost < c["search_s"]:            # road left the picture at a side: turn after it
                turned = 0.0
                if gyro:                                            # gyro: never turn more than search_max_deg
                    if self.search_h0 is None:
                        self.search_h0 = self.imu["heading"]
                    turned = abs(angle_diff(self.imu["heading"], self.search_h0))
                if turned < c["search_max_deg"]:
                    t = c["search_turn"]
                    self.prev_t = now
                    return (t, -t, f"{why} - searching road (turn right)") if self.exit_side > 0 else \
                           (-t, t, f"{why} - searching road (turn left)")
                self.exit_side = 0                                  # turned far enough: stop searching
            if lost < c["lane_lost_stop"]:                          # gap / short miss: keep going, gently
                v = c["min_speed"]
                if lost < c["track_gap_s"]:
                    tg = v * self.steer                             # short gap: keep the curve it was driving
                    self.hold_h = None
                elif gyro:                                          # longer: keep the direction (gyro)
                    if self.hold_h is None:
                        self.hold_h = self.imu["heading"]
                    drift = angle_diff(self.imu["heading"], self.hold_h)   # + = drifted left -> steer right
                    tg = v * float(np.clip(c["hold_gain"] * drift, -0.6, 0.6))
                else:
                    tg = v * self.steer * c["track_hold_turn"]
                held = gyro and lost >= c["track_gap_s"]
                return v + tg, v - tg, f"{why} - road not seen, holding" + (" (gyro)" if held else "")
            self.steer = 0.0
            return 0, 0, "STOP: end of road (or road lost)"
        self.lane_seen = now
        self.search_h0, self.hold_h = None, None
        self.prev_t = now
        geo = lane.get("geo")
        if geo is None:                                             # too few floor points: simple picture steering
            k = 0.006 * (0.5 * lane["offset"] + lane["aim"])
            k = -k
        else:
            # Road model at the MIDDLE of the robot: side offset y (mm, + = road is to the left), angle psi,
            # curvature. Wanted turning curvature = road curvature + corrections (left turn = positive).
            lc = c["track_lc_mm"]
            k = c["track_k_curv"] * geo["curv"] + 2.0 * np.sin(geo["psi"]) / lc + geo["y"] / (lc * lc)
        if lane.get("exit"):
            k += -c["track_exit_gain"] * lane["exit"]               # road leaves the picture: turn harder that way
            self.exit_side = lane["exit"]
        elif abs(k) > 0.003:
            self.exit_side = -int(np.sign(k))                       # remember which way the road was going
        else:
            self.exit_side = 0
        # wheel speeds for that curvature: right - left = k * wheel_base * v  ->  steer value (+ = turn right)
        target = float(np.clip(-k * c["wheel_base_mm"] / 2.0, -c["track_steer_max"], c["track_steer_max"]))
        if lane.get("exit") and lane["exit"] * target < c["track_exit_min_steer"]:
            target = lane["exit"] * c["track_exit_min_steer"]     # road runs out at the side (hairpin): turn HARD
        self.steer = 0.25 * self.steer + 0.75 * target
        v = max(c["min_speed"], speed * (1 - c["curve_slowdown"] * min(1.0, abs(self.steer))))
        tg = v * self.steer                                         # steer 1.0 = inner wheel stops
        return v + tg, v - tg, f"{why}  steer {self.steer:+.2f}"

    def smooth(self, l, r, dt):
        """Ramp the SPEED smoothly (no jerky starts); steering is applied at once.
        Stopping is always immediate."""
        if l == 0 and r == 0:
            self.v = 0.0
            self.l = self.r = 0.0
            return 0, 0
        v, turn = (l + r) / 2.0, (l - r) / 2.0
        step = self.cfg["accel"] * max(0.0, min(dt, 0.2))
        self.v = getattr(self, "v", 0.0)
        self.v += float(np.clip(v - self.v, -step, step))
        if abs(v) < 1:                       # turning on the spot: no ramp needed
            self.v = 0.0
        cap = self.cfg.get("max_speed", 255)
        self.l = float(np.clip(self.v + turn, -cap, cap))
        self.r = float(np.clip(self.v - turn, -cap, cap))
        return int(self.l), int(self.r)


# ======================================================================================
# DRAWING
# ======================================================================================
def draw(frame, cfg, dets, cands, light, lane, reason, lr, mode, info):
    H, W = frame.shape[:2]
    for n, cf, (x1, y1, x2, y2) in dets:
        col = (0, 0, 255) if n in PERSON_NAMES else (255, 0, 255)
        cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), col, 2)
        cv2.putText(frame, f"{n} {cf:.2f}", (int(x1), max(12, int(y1) - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
    for d in cands:
        x, y, bw, bh = d["box"]
        cv2.rectangle(frame, (x - 3, y - 3), (x + bw + 3, y + bh + 3), BGR[d["colour"]], 2)
        if d.get("src") == "model":
            cv2.putText(frame, d["colour"] + " (trained)", (x, y + bh + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, BGR[d["colour"]], 1)
    zy = int(H * cfg["light_zone"])
    cv2.line(frame, (0, zy), (W, zy), (0, 140, 255), 1)
    if lane is not None:
        y0 = lane["y0"]
        cv2.line(frame, (0, y0), (W, y0), (200, 200, 200), 1)
        if lane.get("chain"):                                   # track: draw the followed road as a chain
            cv2.polylines(frame, [np.array(lane["chain"], np.int32)], False, (255, 255, 0), 3)
            for mx, my in lane.get("marks", []):               # green = the white lines it measured
                cv2.circle(frame, (mx, my), 5, (0, 255, 0), -1)
        for side, f in ({} if lane.get("chain") else lane["fits"]).items():
            if f is not None:
                ya, yb = int(H * 0.0) + 4, H - y0 - 4
                p1 = (int(LaneFinder.x_at(f, ya)), y0 + ya)
                p2 = (int(LaneFinder.x_at(f, yb)), y0 + yb)
                cv2.line(frame, p1, p2, (255, 255, 0), 3)
        cv2.circle(frame, (int(lane["cn"]), y0 + lane["near"]), 7, (0, 255, 255), -1)
        if lane["cf"] is not None:
            cv2.circle(frame, (int(lane["cf"]), y0 + lane["far"]), 5, (0, 200, 255), -1)
    cv2.line(frame, (W // 2, H - 25), (W // 2, H), (255, 255, 255), 2)
    cv2.rectangle(frame, (0, 0), (W, 56), (0, 0, 0), -1)
    col = (0, 0, 255) if reason.startswith("STOP") else ((0, 200, 255) if mode != "AUTO" else (0, 220, 0))
    cv2.putText(frame, reason, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2)
    cv2.putText(frame, f"{mode}  L {lr[0]:4d} R {lr[1]:4d}  light: {light or '-'}  {info}", (8, 46),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)


def debug_view(frame, lanes, cfg):
    H, W = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    v = hsv[:, :, 2]
    bright = ((v >= cfg["lamp_min_v"]) * 255).astype(np.uint8)
    tiles = [cv2.putText(cv2.cvtColor(bright, cv2.COLOR_GRAY2BGR), "bright (lamp candidates)", (8, 24),
                         cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)]
    lm = np.zeros((H, W), np.uint8)
    if lanes is not None and lanes.mask is not None:
        lm[H - lanes.mask.shape[0]:] = lanes.mask
    tiles.append(cv2.putText(cv2.cvtColor(lm, cv2.COLOR_GRAY2BGR), "lane tape", (8, 24),
                             cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2))
    return cv2.resize(np.hstack(tiles), (W, H // 2))


# ======================================================================================
# CALIBRATION
# ======================================================================================
def calibrate(cam, cfg):
    print(__doc__.split("RUN")[0])
    help_lines = ["1 = click RED   2 = YELLOW   3 = GREEN   4 = lane TAPE / BLUE line   P = paper/glow lights",
                  "E/e exposure +/-   A auto exposure on/off   S save   Q quit"]
    target, last = None, None
    state = {"click": None}

    def on_mouse(ev, x, y, flags, param):
        if ev == cv2.EVENT_LBUTTONDOWN:
            state["click"] = (x, y)
        state["hover"] = (x, y)

    cv2.namedWindow("calibrate")
    cv2.setMouseCallback("calibrate", on_mouse)
    while True:
        frame, _ = cam.read()
        if frame is not None and cfg["light_mode"] != "glow":
            frame = white_balance(frame, cfg)
        if frame is None:
            continue
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        show = frame.copy()
        lf = LightFinder(cfg)
        found = lf.candidates_paper(frame) if cfg["light_mode"] != "glow" else lf.candidates(frame)
        for (x, y, bw, bh), why in lf.rejected:
            cv2.rectangle(show, (x - 3, y - 3), (x + bw + 3, y + bh + 3), (150, 150, 150), 1)
            cv2.putText(show, why, (x, y + bh + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)
        for d in found:
            x, y, bw, bh = d["box"]
            cv2.rectangle(show, (x - 3, y - 3), (x + bw + 3, y + bh + 3), BGR[d["colour"]], 2)
            cv2.putText(show, d["colour"], (x, y - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, BGR[d["colour"]], 2)
        if state.get("hover"):
            hx, hy = state["hover"]
            if 0 <= hy < hsv.shape[0] and 0 <= hx < hsv.shape[1]:
                hh, ss, vv = hsv[hy, hx]
                cv2.putText(show, f"H{hh} S{ss} V{vv}", (hx + 10, hy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
        if state["click"] and target:
            x, y = state["click"]
            r = 12
            patch = hsv[max(0, y - r):y + r, max(0, x - r):x + r].reshape(-1, 3)
            if target == "tape":
                med = np.median(patch, axis=0)
                lo = [max(0, int(med[0] - 12)), max(0, int(np.percentile(patch[:, 1], 5) - 30)), max(0, int(np.percentile(patch[:, 2], 5) - 40))]
                hi = [min(179, int(med[0] + 12)), 255, 255]
                cfg["tape_hsv"] = [lo, hi]
                cfg["blue_hsv"] = [lo, hi]                     # (--tape track: the blue centre line)
                last = f"tape / blue line HSV {lo} - {hi}"
            else:
                vmin = 40 if cfg["light_mode"] != "glow" else 100
                col = patch[(patch[:, 1] >= 45) & (patch[:, 2] >= vmin)]
                if len(col) < 10:
                    last = "not enough colour there - click the coloured EDGE of the lamp, or lower exposure"
                else:
                    hues = col[:, 0].astype(int)
                    if target == "red":                       # red sits around 0/180: make it continuous
                        hues = np.where(hues > 90, hues - 180, hues)
                    lo, hi = int(np.percentile(hues, 5)) - 6, int(np.percentile(hues, 95)) + 6
                    if lo < 0 and hi >= 0:
                        rng = [[0, min(179, hi)], [180 + lo, 179]]
                    elif hi < 0:
                        rng = [[180 + lo, 180 + hi]]
                    else:
                        rng = [[max(0, lo), min(179, hi)]]
                    cfg["hue"][target] = rng
                    cfg["color_min_s"] = int(min(cfg["color_min_s"], max(40, np.percentile(col[:, 1], 10) - 15)))
                    if cfg["light_mode"] != "glow":
                        cfg["paper_min_s"] = int(min(cfg["paper_min_s"], max(35, np.percentile(col[:, 1], 10) - 15)))
                        cfg["paper_min_v"] = int(min(cfg["paper_min_v"], max(35, np.percentile(col[:, 2], 10) - 20)))
                    # adapt the brightness rules to THIS lamp (dim LEDs / low exposure)
                    pv = patch[:, 2].astype(int)
                    top = int(np.percentile(pv, 95))
                    cfg["lamp_core_v"] = int(min(cfg["lamp_core_v"], max(150, top - 10)))
                    cfg["lamp_min_v"] = int(min(cfg["lamp_min_v"], max(120, top - 45)))
                    last = (f"{target} hue {rng}  min S {cfg['color_min_s']}  "
                            f"core V {cfg['lamp_core_v']}  min V {cfg['lamp_min_v']}")
            print(last)
            state["click"] = None
        cv2.rectangle(show, (0, 0), (show.shape[1], 66), (0, 0, 0), -1)
        cv2.putText(show, help_lines[0], (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(show, help_lines[1], (6, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        exp = "auto" if cfg["auto_exposure"] else str(cfg["exposure"])
        cv2.putText(show, f"lights: {cfg['light_mode']}  now: {target or 'choose 1-4'}  exposure: {exp}  {last or ''}", (6, 56),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        cv2.imshow("calibrate", show)
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        elif k in (ord("1"), ord("2"), ord("3"), ord("4")):
            target = {ord("1"): "red", ord("2"): "yellow", ord("3"): "green", ord("4"): "tape"}[k]
        elif k in (ord("e"), ord("E")):
            cfg["auto_exposure"] = False
            cfg["exposure"] = int(cfg["exposure"]) + (1 if k == ord("E") else -1)
            cam.set_exposure(False, cfg["exposure"])
        elif k == ord("p"):
            cfg["light_mode"] = "glow" if cfg["light_mode"] != "glow" else "paper"
            last = "traffic lights: " + cfg["light_mode"]
        elif k == ord("a"):
            cfg["auto_exposure"] = not cfg["auto_exposure"]
            cam.set_exposure(cfg["auto_exposure"], cfg["exposure"])
        elif k == ord("s"):
            save_config(cfg)
            last = "saved"
    cv2.destroyAllWindows()


# ======================================================================================
# MAIN
# ======================================================================================
def process(frame, cfg, lights, lanes, dets, tape):
    H, W = frame.shape[:2]
    if tape == "track":
        # On the mat, things lying flat on the floor (printed dots) look squashed and sit low in the picture.
        # Traffic lights stand UP: keep only light boxes high in the picture and roughly as tall as wide.
        ylim = cfg["track_light_y"] * H
        dets = [(n, cf, b) for n, cf, b in dets
                if not any(n in COLOR_NAMES[k] for k in COLOR_NAMES)
                or ((b[1] + b[3]) / 2 < ylim and (b[3] - b[1]) >= 0.6 * (b[2] - b[0]))]
    light_box = None
    for n, _, b in dets:
        if n in LIGHT_NAMES:
            light_box = b
            break
    stops = [b for n, _, b in dets if n in STOP_NAMES]
    lframe = frame
    if stops:                                   # a red stop sign must never count as a RED LIGHT: hide it from the colour finder
        lframe = frame.copy()
        for x1, y1, x2, y2 in stops:
            mx, my = 0.15 * (x2 - x1), 0.15 * (y2 - y1)
            cv2.rectangle(lframe, (int(x1 - mx), int(y1 - my)), (int(x2 + mx), int(y2 + my)), (128, 128, 128), -1)
    stable, raw, cands = lights.update(lframe, light_box, dets)
    lane = lanes.detect(frame) if tape != "none" else None
    return stable, cands, lane


def apply_camera_and_pi(cfg, a=None):
    """Settings that depend on the machine and the lens (also used by take_photos / camera_measure)."""
    if ON_PI and not (a is not None and getattr(a, "no_pi_tune", False)):
        cfg["width"], cfg["height"] = cfg["pi_width"], cfg["pi_height"]
        cfg["yolo_size"] = min(cfg["yolo_size"], cfg["pi_yolo_size"])
        cfg["det_max_rate"] = min(cfg["det_max_rate"], cfg["pi_det_rate"])
        print(f"Raspberry Pi: camera {cfg['width']}x{cfg['height']}, detector {cfg['yolo_size']} px, "
              f"max {cfg['det_max_rate']} checks/s")
    if cfg.get("fisheye"):
        cfg["cam_hfov_deg"] = cfg["undistort_hfov_deg"]    # the straightened picture is a normal camera picture


def main():
    ap = argparse.ArgumentParser(description="Robot vision driver")
    ap.add_argument("--port", default=None)
    ap.add_argument("--cam", default="auto", help="auto (Pi: ribbon camera, laptop: webcam 0), pi, 0, 1 ...")
    default_model = os.path.join(HERE, "best.pt") if os.path.exists(os.path.join(HERE, "best.pt")) else "yolov8n.pt"
    ap.add_argument("--model", default=default_model, help="default: best.pt next to this script if it exists")
    ap.add_argument("--tape", default="white", choices=["white", "black", "color", "track", "none"],
                    help="track = the competition road (black road, blue centre line, white mat)")
    ap.add_argument("--follow", default="lanes", choices=["lanes", "line"])
    ap.add_argument("--lights", default=None, choices=["glow", "paper", "model"],
                    help="glow = real lamps, paper = circles on white paper, model = only the trained model "
                         "(a trained model's lights are ALSO used in glow/paper mode)")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--image", default=None)
    ap.add_argument("--lite", action="store_true",
                    help="lighter for slow laptops: 640x480 camera, smaller detector, 8 checks/s")
    ap.add_argument("--no-pi-tune", action="store_true", help="Pi: do NOT switch to the lighter Pi settings")
    ap.add_argument("--track-style", choices=["white_road", "black_road"], default=None,
                    help="--tape track: white_road = new mat (white road, black lines), black_road = old mat")
    ap.add_argument("--headless", action="store_true",
                    help="no video window (robot without a screen). Keys come from the terminal: g / s / q + Enter")
    ap.add_argument("--go-after", type=float, default=0,
                    help="start driving by itself this many seconds after everything is ready (robot without a screen)")
    a = ap.parse_args()
    cfg = load_config()
    if a.track_style:
        cfg["track_style"] = a.track_style
    apply_camera_and_pi(cfg, a)
    if a.lights:
        cfg["light_mode"] = a.lights
    print("Traffic lights:", cfg["light_mode"])

    if a.image:                                       # ---- one photo ----
        frame = cv2.imread(a.image)
        if frame is None:
            sys.exit("Cannot read " + a.image)
        det = Detector(a.model, cfg)
        dets = det.run(frame)
        lights, brain = LightFinder(cfg), Brain(cfg, a.tape)
        lanes = TrackFinder(cfg) if a.tape == "track" else LaneFinder(cfg, a.tape, a.follow)
        for _ in range(cfg["light_votes"]):
            light, cands, lane = process(frame, cfg, lights, lanes, dets, a.tape)
        for _ in range(cfg["obj_votes"]):
            l, r, why = brain.decide(frame.shape, dets, light, lane, time.time())
        print("objects:", [(n, round(c, 2)) for n, c, _ in dets])
        print("light:", light, "| lamps:", [d["colour"] for d in cands])
        print("lane:", None if lane is None else {k: round(lane[k], 2) for k in ("offset", "heading", "conf")})
        print("decision:", why, int(l), int(r))
        draw(frame, cfg, dets, cands, light, lane, why, (int(l), int(r)), "PHOTO", "")
        out = os.path.join(os.getcwd(), "result.jpg")
        cv2.imwrite(out, frame)
        print("saved", out)
        return

    if a.lite:
        cfg.update({"width": 640, "height": 480, "yolo_size": min(cfg["yolo_size"], 416 if not ON_PI else 256),
                    "det_max_rate": min(cfg["det_max_rate"], 8 if not ON_PI else 4)})
        if ON_PI:
            cfg["proc_width"] = 480
        print(f"LITE mode: 640x480 camera, detector {cfg['yolo_size']} px, {cfg['det_max_rate']} checks per second")
    t_start = time.time()
    print("[1/3] Opening camera ...")
    cam = Camera(a.cam, cfg)
    if a.calibrate:
        calibrate(cam, cfg)
        cam.close()
        return

    print(f"[2/3] Loading detector (can take 10-20 s the first time) ... ({time.time() - t_start:.0f} s)")
    det = Detector(a.model, cfg, cam)
    if a.tape == "track":
        cfg["light_zone"] = min(cfg["light_zone"], cfg["track_light_y"])   # colour lights: upper part only
        mat = ("NEW mat: middle between the two BLACK lines" if cfg.get("track_style") == "white_road"
               else "OLD mat: black road / white lines / blue centre line")
        print(f"TRACK mode ({mat}). Camera looks DOWN about {cfg['cam_tilt_deg']:.0f} deg, "
              f"lens {cfg['cam_height_mm']} mm above the floor, view {cfg['cam_hfov_deg']:.0f} deg wide.")
    lights, brain = LightFinder(cfg), Brain(cfg, a.tape)
    lanes = TrackFinder(cfg) if a.tape == "track" else LaneFinder(cfg, a.tape, a.follow)
    print(f"[3/3] Connecting to the Arduino ... ({time.time() - t_start:.0f} s)")
    robot = Robot(a.port, a.dry_run)
    print(f"Ready after {time.time() - t_start:.0f} s - the video window opens now.")
    slow_warned = 0.0
    pending_key = None
    paused, manual, manual_lr, show_debug = True, False, (0, 0), False
    t_prev, fps, last_reason, last_stamp = time.time(), 0.0, "", 0.0
    stall_prev, still_s, boost_until = None, 0.0, 0.0       # "stuck on a crease" detection
    blackbox = deque(maxlen=int(cfg["blackbox_s"] * 12))     # last seconds of driving (camera view with drawings)
    last_drive_t, last_box_save = 0.0, 0.0
    headless = a.headless or (sys.platform.startswith("linux") and not os.environ.get("DISPLAY")
                              and not os.environ.get("WAYLAND_DISPLAY"))
    keyq = deque()
    if headless:
        print("NO SCREEN mode: type  g + Enter = go,  s + Enter = stop,  q + Enter = quit,  +/- + Enter = speed")
        print("   (safety: pick the robot up and tilt it = it stops; it also stops by itself at the end of the road)")

        def read_terminal():
            keymap = {"g": ord(" "), "s": 27, "q": ord("q"), "+": ord("+"), "-": ord("-"), "b": ord("b"), "t": ord("t")}
            for ln in sys.stdin:
                c = ln.strip()[:1].lower()
                if c == "g" and not paused:
                    continue                                  # already driving
                if c in keymap:
                    keyq.append(keymap[c])
        threading.Thread(target=read_terminal, daemon=True).start()
    else:
        print("Started PAUSED - click the video window and press SPACE to drive.")
        print("Keys: SPACE go/pause   ESC emergency stop   + / - speed   M manual   V debug   Q quit")

    def get_key():
        if headless:
            time.sleep(0.001)
            return keyq.popleft() if keyq else 255
        return cv2.waitKey(1) & 0xFF

    go_at = time.time() + a.go_after if a.go_after > 0 else None
    last_count = None
    if go_at:
        print(f"Starts driving BY ITSELF in {a.go_after:.0f} s - put it at START now. (s + Enter / ESC = stay stopped)")
    try:
        while True:
            frame, stamp = cam.read()
            if frame is None or stamp == last_stamp:
                time.sleep(0.003)
                if frame is None:
                    continue
                if stamp == last_stamp:
                    robot.send(brain.l, brain.r)          # keep the Arduino watchdog fed
                    k = get_key()
                    if k == ord("q"):
                        break
                    if k != 255:
                        pending_key = k                   # remember it - handled with the next picture
                    continue
            dt = stamp - last_stamp if last_stamp else 0.05      # time between camera frames
            last_stamp = stamp
            now = time.time()
            t_prev = now
            fps = 0.9 * fps + 0.1 / max(1e-3, dt)

            dets, fresh = det.latest() if det.model is not None else ([], True)
            t_step = time.time()
            light, cands, lane = process(frame, cfg, lights, lanes, dets, a.tape)
            if time.time() - t_step > 0.5 and time.time() - slow_warned > 5:
                slow_warned = time.time()
                print(f"!! picture analysis took {time.time() - t_step:.1f} s - laptop too slow? try LITE=--lite in SETTINGS.bat")
            imu = robot.imu()
            l, r, why = brain.decide(frame.shape, dets, light, lane, now, imu)
            # Distance sensor: the Arduino's last-moment crash guard works ON ITS OWN. This program only shows it.
            dist = robot.distance()
            if det.model is not None and not fresh:
                l, r, why = 0, 0, "STOP: object detector too slow / frozen"
            if paused:
                l, r, why = 0, 0, "PAUSED - press SPACE to drive (would do: " + why + ")"
            if manual:
                l, r = manual_lr
                why = "MANUAL - W A S D, X = stop, M = back to auto"
            # Stuck on a crease: the wheels are told to drive but the picture doesn't change -> short extra push
            small = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (80, 45))[15:]
            diff = float(np.mean(cv2.absdiff(small, stall_prev))) if stall_prev is not None else 99.0
            stall_prev = small
            driving = not paused and not manual and not a.dry_run and l > 0 and r > 0
            still_s = still_s + dt if (driving and diff < cfg["stall_diff"]) else 0.0
            if still_s > cfg["stall_s"]:
                boost_until, still_s = now + cfg["boost_s"], 0.0
                print(time.strftime("%H:%M:%S"), "(stuck? extra push)")
            if driving and now < boost_until:
                l, r, why = l + cfg["boost_pwm"], r + cfg["boost_pwm"], why + "  (push)"
            l, r = brain.smooth(l, r, dt)
            t_send = time.time()
            robot.send(l, r, force=(l == 0 and r == 0))
            if time.time() - t_send > 0.3 and time.time() - slow_warned > 5:
                slow_warned = time.time()
                print(f"!! sending to the Arduino took {time.time() - t_send:.1f} s - USB problem / port used by another program?")
            short = why.split("  steer")[0].split(" (")[0]
            if short != last_reason:                              # log only when the situation changes
                last_reason = short
                print(time.strftime("%H:%M:%S"), why)

            mode = "MANUAL" if manual else ("PAUSED" if paused else "AUTO")
            info = (f"speed {cfg['base_speed']}  {fps:4.1f} fps  det {det.fps:4.1f}/s  "
                    + (f"dist {dist} mm  " if dist is not None else "")
                    + (f"cam tilt ~{lanes.tilt_est:.0f} deg  " if getattr(lanes, "tilt_est", None) else "") + robot.status)
            draw(frame, cfg, dets, cands, light, lane, why, (l, r), mode, info)
            if not a.dry_run:                                     # distance sensor, big and separate
                Hh = frame.shape[0]
                if dist is None:
                    dtxt, dcol = "distance: --", (150, 150, 150)
                elif robot.guard_active():
                    dtxt, dcol = f"distance: {dist / 10:.0f} cm  CRASH GUARD", (0, 0, 255)
                else:
                    dtxt, dcol = f"distance: {dist / 10:.0f} cm", (200, 200, 200)
                if imu is not None:
                    gtxt = f"gyro: turned {imu['heading']:+.0f} deg  tilt {imu['tilt']} deg"
                    gcol = (0, 0, 255) if brain.tipped else (200, 200, 200)
                else:
                    gtxt, gcol = "gyro: --", (150, 150, 150)
                cv2.rectangle(frame, (0, Hh - 24), (min(frame.shape[1], 560), Hh), (0, 0, 0), -1)
                cv2.putText(frame, dtxt, (6, Hh - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.5, dcol, 1)
                cv2.putText(frame, gtxt, (250, Hh - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.5, gcol, 1)
            if show_debug:
                for (x, y, bw, bh), rj in lights.rejected:
                    cv2.rectangle(frame, (x - 3, y - 3), (x + bw + 3, y + bh + 3), (150, 150, 150), 1)
                    cv2.putText(frame, rj, (x, y + bh + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)
            if not headless:
                cv2.imshow("robot camera", frame)
                if show_debug:
                    cv2.imshow("debug", debug_view(frame, lanes, cfg))
            # BLACK BOX: always keep the last seconds of driving; saved as a video when something goes wrong
            if not paused or time.time() - last_drive_t < 2.0:
                blackbox.append(cv2.resize(frame, (640, int(640 * frame.shape[0] / frame.shape[1]) // 2 * 2)))
                if not paused:
                    last_drive_t = time.time()
            if "end of road" in why and not paused and time.time() - last_box_save > 10:
                last_box_save = save_blackbox(blackbox, "road_lost")

            k = get_key()
            if go_at and time.time() >= go_at:            # --go-after: start by itself (once)
                go_at = None
                if paused:
                    k = ord(" ")
                    print(time.strftime("%H:%M:%S"), "GO (started by itself)")
            elif go_at and int(go_at - time.time()) + 1 != last_count:
                last_count = int(go_at - time.time()) + 1
                print(f"   starting in {last_count} s ...")
            if k == 255 and pending_key is not None:
                k = pending_key
            pending_key = None
            if k == ord("q"):
                break
            elif k == 27 or k == 13:                     # ESC / ENTER = emergency stop (pause)
                go_at = None
                was_driving = not paused
                paused, manual = True, False
                brain.smooth(0, 0, 0)
                robot.send(0, 0, force=True)
                print(time.strftime("%H:%M:%S"), "EMERGENCY STOP (paused) - SPACE to go again")
                if was_driving:
                    last_box_save = save_blackbox(blackbox, "esc")
            elif k == ord("b"):                          # B = save the last seconds as a video now
                last_box_save = save_blackbox(blackbox, "manual")
            elif k == ord("t") and getattr(lanes, "tilt_est", None):   # T = remember the measured camera angle
                cfg["cam_tilt_deg"] = round(float(lanes.tilt_est), 1)
                lanes.base_tilt = cfg["cam_tilt_deg"]
                save_config(cfg)
                print(f"camera angle {cfg['cam_tilt_deg']} deg saved")
            elif k == ord(" "):
                paused = not paused
                brain.lane_seen = time.time()
                if not paused:
                    robot.zero_heading()                 # gyro: "turned" counts from here
            elif k in (ord("+"), ord("=")):
                cfg["base_speed"] = min(cfg["max_speed"], cfg["base_speed"] + 10)
                cfg["slow_speed"] = max(cfg["min_speed"], cfg["base_speed"] - 20)
                print("speed", cfg["base_speed"])
            elif k in (ord("-"), ord("_")):
                cfg["base_speed"] = max(cfg["min_speed"], cfg["base_speed"] - 10)
                cfg["slow_speed"] = max(cfg["min_speed"], cfg["base_speed"] - 20)
                print("speed", cfg["base_speed"])
            elif k == ord("m"):
                manual, manual_lr = not manual, (0, 0)
            elif k == ord("v"):
                show_debug = not show_debug
                if not show_debug:
                    cv2.destroyWindow("debug")
            elif manual and k != 255:
                b = cfg["base_speed"]
                t = cfg["manual_turn"]
                manual_lr = {ord("w"): (b, b), ord("s"): (-b, -b), ord("a"): (-t, t),
                             ord("d"): (t, -t), ord("x"): (0, 0)}.get(k, manual_lr)
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()
        det.running = False
        cam.close()
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        if getattr(lanes, "tilt_est", None):
            print(f"measured camera angle: {lanes.tilt_est:.0f} deg (setting: {cfg['cam_tilt_deg']:.0f})")
        print("stopped")


if __name__ == "__main__":
    main()
