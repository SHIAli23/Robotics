"""
vision_drive.py  (version 4)  -  the laptop watches the webcam and drives the robot via the Arduino.

    webcam (HD) --> this program --> USB --> Arduino (robot_vision.ino) --> motors

WHAT IT DOES (most important first)
  1. dog / figure / person in the robot's path  -> STOP until it is gone
  2. (distance sensor = last-moment CRASH GUARD on the Arduino, closer than 5 cm only. This program
     does NOTHING with it except show the number - the camera alone drives.)
  3. RED traffic light                         -> STOP until it is no longer red
  4. STOP sign                                 -> stop 3 s, then drive on
  5. YELLOW traffic light                      -> drive slowly
  6. otherwise                                 -> follow the lane (or drive straight with --tape none)
  7. lane lost for more than 1 s               -> STOP

HOW IT STAYS RELIABLE
  * Traffic lights - two independent finders, results are combined:
      - colour finder: round coloured circle on white paper (paper mode) or a glowing lamp (glow mode)
      - trained model (best.pt with red_light / yellow_light / green_light): every box it finds is
        double-checked - the box must really contain that colour.
    Several colours at once -> the safest wins (red > yellow > green). A colour must be seen in 4 of the
    last 8 frames before the robot reacts, so one wrong frame never stops / starts it.
  * Lighting: camera auto-exposure + auto-white-balance, plus our own white balance from the grey parts of
    the picture (warm lamps / daylight), lane brightness evened out (CLAHE), calibration saved per room.
  * Camera in HD (1280x720, MJPG). The detector sees the HD picture; lanes/lights use a 640-wide copy.
  * Camera and detector run in their own threads. The Arduino stops by itself if commands stop.

RUN  (or just double-click the .bat files)
  py -3.12 vision_drive.py --calibrate        teach it your card colours / tape (do this first!)
  py -3.12 vision_drive.py --dry-run          camera + detection only, no Arduino
  py -3.12 vision_drive.py --port COM5        drive (starts PAUSED - press SPACE to go)
  options: --tape white|black|color|none   --lights paper|glow|model   --cam 1   --model best.pt|none
           (best.pt next to this script is used automatically)

KEYS (drive window - click on it first)
  SPACE pause / go     ESC or ENTER emergency stop     + / - faster / slower
  M manual (W A S D drive, X stop)     V debug views     Q quit (robot stops)
"""
import argparse
import json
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
CONFIG_FILE = os.path.join(HERE, "vision_config.json")

# ======================================================================================
# DEFAULT SETTINGS  (vision_config.json overrides these; --calibrate writes that file)
# ======================================================================================
DEFAULTS = {
    # ---- driving ----
    "config_version": 6,
    "base_speed": 95,           # normal speed (0-255) - slow, easy to present. Change live with + / - while driving
    "slow_speed": 85,           # speed at a yellow light
    "min_speed": 80,            # never slower than this while driving (motors stall below)
    "max_speed": 140,           # no wheel ever gets more than this (safety cap)
    "manual_turn": 150,         # wheel speed when turning with A / D in manual mode
    "turn_gain": 95,           # how strongly steering changes the wheel speeds
    "kp": 1.0,                  # steering: reaction to being off-centre
    "kd": 0.15,                 # steering: damping (stops left-right wobble)
    "k_heading": 0.6,           # steering: reaction to the lane bending ahead
    "curve_slowdown": 0.35,     # slow down this much (fraction) in sharp curves
    "accel": 300,               # max change of a wheel speed per second (smooth starts)
    "stop_sign_wait": 3.0,
    "stop_sign_ignore": 6.0,
    "lane_lost_stop": 1.0,      # seconds without a lane before stopping

    # ---- camera ----
    "width": 1280, "height": 720,   # ask the webcam for HD (falls back if it can't)
    "proc_width": 640,          # pictures are shrunk to this width for lanes/lights (fast + steady)
    "auto_wb": True,            # even out the colour of the room light (yellow lamps, blue daylight)
    "auto_exposure": True,      # False = fixed exposure below (better for LED lights)
    "exposure": -6,             # DirectShow: -1 (bright) ... -13 (dark)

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
    "tape_min_px": 3,
    "tape_max_frac": 0.15,      # a tape crossing wider than 15 % of the picture is not tape

    # ---- objects (YOLO) ----
    "yolo_conf": 0.40,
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
    if os.path.exists(CONFIG_FILE):
        try:
            with open(CONFIG_FILE) as f:
                user = json.load(f)
            if user.get("config_version", 0) < DEFAULTS["config_version"]:
                # file from an older version: keep only what calibration measured, new defaults for the rest
                keep = {"hue", "paper_min_s", "paper_min_v", "lamp_core_v", "lamp_min_v", "color_min_s",
                        "tape_hsv", "auto_exposure", "exposure", "light_mode"}
                user = {k: v for k, v in user.items() if k in keep}
                print("Old vision_config.json: kept your calibration, new speeds / settings")
            for k, v in user.items():
                if k == "hue" and isinstance(v, dict):
                    cfg["hue"].update(v)
                else:
                    cfg[k] = v
            print("Loaded", CONFIG_FILE)
        except Exception as e:
            print("Could not read vision_config.json (", e, ") - using defaults")
    return cfg


def save_config(cfg):
    with open(CONFIG_FILE, "w") as f:
        json.dump(cfg, f, indent=2)
    print("Saved", CONFIG_FILE)


# ======================================================================================
# CAMERA (own thread - always hands out the newest picture)
# ======================================================================================
class Camera:
    def __init__(self, index, cfg):
        api = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
        self.cap = cv2.VideoCapture(index, api)
        if not self.cap.isOpened():
            sys.exit(f"Camera {index} not found. Try --cam 1")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # needed for HD at 30 fps over USB
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg["width"])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg["height"])
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.cap.set(cv2.CAP_PROP_AUTOFOCUS, 1)
        self.cap.set(cv2.CAP_PROP_AUTO_WB, 1)
        self.proc_width = cfg.get("proc_width", 640)
        self.set_exposure(cfg["auto_exposure"], cfg["exposure"])
        self.frame, self.stamp, self.lock, self.running = None, 0.0, threading.Lock(), True
        threading.Thread(target=self._loop, daemon=True).start()
        t0 = time.time()
        while self.frame is None and time.time() - t0 < 5:
            time.sleep(0.05)
        if self.frame is None:
            sys.exit("Camera opened but gives no picture. Close other camera apps or try --cam 1")
        print(f"Camera: {self.frame.shape[1]} x {self.frame.shape[0]}")

    def set_exposure(self, auto, value):
        if sys.platform.startswith("win"):
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.75 if auto else 0.25)
        else:
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3 if auto else 1)
        if not auto:
            self.cap.set(cv2.CAP_PROP_EXPOSURE, value)

    def _loop(self):
        fails = 0
        while self.running:
            ok, f = self.cap.read()
            if ok:
                fails = 0
                with self.lock:
                    self.frame, self.stamp = f, time.time()
            else:
                fails += 1
                time.sleep(0.02)
                if fails > 100:
                    print("Camera stopped giving pictures")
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
        time.sleep(0.05)
        self.cap.release()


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
        try:
            from ultralytics import YOLO
            try:
                import torch
                torch.set_num_threads(max(1, (os.cpu_count() or 4) // 2))   # leave half the CPU for camera + window
            except Exception:
                pass
            self.model = YOLO(model_path)
            self.model(np.zeros((cfg["height"], cfg["width"], 3), np.uint8), imgsz=cfg["yolo_size"], verbose=False)
            names = [n.lower() for n in self.model.names.values()]
            self.has_lights = any(n in COLOR_NAMES[c] for n in names for c in COLOR_NAMES)
            print("Object detector ready:", model_path, "classes:", names[:12], "...")
        except Exception as e:
            print("!! Object detector NOT available (", e, ")")
            print("!! The robot will NOT stop for figures/people. Install: py -3.12 -m pip install ultralytics")
            self.model = None
        if self.model is not None and camera is not None:
            threading.Thread(target=self._loop, daemon=True).start()

    def run(self, frame):
        if self.model is None:
            return []
        r = self.model(frame, imgsz=self.cfg["yolo_size"], conf=self.cfg["yolo_conf"], verbose=False)[0]
        return [(self.model.names[int(b.cls)].lower(), float(b.conf), b.xyxy[0].tolist()) for b in r.boxes]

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
class Robot:
    def __init__(self, port, dry):
        self.port_arg, self.dry, self.ser, self.last_try, self.last_send = port, dry, None, 0.0, 0.0
        self.dist, self.dist_t, self.rx = None, 0.0, b""
        self.guard, self.guard_mm, self.guard_sent = False, 80, None
        self.connecting = False
        self.status = "dry run (no Arduino)" if dry else "connecting..."
        if not dry and serial is None:
            sys.exit("pyserial missing:  py -3.12 -m pip install pyserial")
        self.connect()

    def find_port(self):
        if self.port_arg:
            return self.port_arg
        for p in serial.tools.list_ports.comports():
            txt = f"{p.description} {p.manufacturer} {p.hwid}".lower()
            if any(k in txt for k in ("arduino", "ch340", "ch341", "usb serial", "usb-serial", "wch", "2341:", "1a86:")):
                return p.device
        return None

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
            self.status = "Arduino NOT found - plug it in or use --port COMx"
            return
        try:
            self.ser = serial.Serial(port, 115200, timeout=0, write_timeout=0.2)
            time.sleep(2.0)                     # Arduino restarts when the port opens
            self.ser.reset_input_buffer()
            self.status = f"Arduino on {port}"
            self.guard_sent = None                  # tell the (restarted) Arduino the guard distance again
            print(self.status)
        except Exception as e:
            self.ser = None
            msg = str(e)
            if "Access is denied" in msg or "PermissionError" in msg:
                self.status = f"{port} busy - close the Arduino IDE / Serial Monitor"
            elif "FileNotFound" in msg or "could not open port" in msg or "configure port" in msg:
                self.status = f"Arduino gone from USB ({port}) - cable loose or SHORT CIRCUIT (bare wires touching?)"
            else:
                self.status = f"cannot open {port}: {msg[:60]}"
            print(self.status)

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
                    elif ln.strip():
                        print("Arduino says:", ln.strip().decode(errors="replace"))
            self.last_send = now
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
class Brain:
    def __init__(self, cfg, tape):
        self.cfg, self.tape = cfg, tape
        self.person = Vote(cfg["obj_window"], cfg["obj_votes"])
        self.stop_seen = Vote(cfg["obj_window"], cfg["obj_votes"])
        self.stop_until, self.stop_ignore_until = 0.0, 0.0
        self.lane_seen, self.prev_err, self.prev_t, self.steer = time.time(), 0.0, time.time(), 0.0
        self.l, self.r = 0.0, 0.0

    def in_path(self, box, W, H, name="person"):
        x1, y1, x2, y2 = box
        lo, hi = W * (1 - self.cfg["path_width"]) / 2, W * (1 + self.cfg["path_width"]) / 2
        min_h = self.cfg["person_min_h"] if name in ("person", "pedestrian") else self.cfg["figure_min_h"]
        return (y2 - y1) >= min_h * H and x2 > lo and x1 < hi

    def decide(self, frame_shape, dets, light, lane, now):
        H, W = frame_shape[:2]
        c = self.cfg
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
        for side, f in lane["fits"].items():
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
    help_lines = ["1 = click RED   2 = YELLOW   3 = GREEN   4 = lane TAPE   P = paper/glow lights",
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
                last = f"tape HSV {lo} - {hi}"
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
    light_box = None
    for n, _, b in dets:
        if n in LIGHT_NAMES:
            light_box = b
            break
    stable, raw, cands = lights.update(frame, light_box, dets)
    lane = lanes.detect(frame) if tape != "none" else None
    return stable, cands, lane


def main():
    ap = argparse.ArgumentParser(description="Robot vision driver")
    ap.add_argument("--port", default=None)
    ap.add_argument("--cam", type=int, default=0)
    default_model = os.path.join(HERE, "best.pt") if os.path.exists(os.path.join(HERE, "best.pt")) else "yolov8n.pt"
    ap.add_argument("--model", default=default_model, help="default: best.pt next to this script if it exists")
    ap.add_argument("--tape", default="white", choices=["white", "black", "color", "none"])
    ap.add_argument("--follow", default="lanes", choices=["lanes", "line"])
    ap.add_argument("--lights", default=None, choices=["glow", "paper", "model"],
                    help="glow = real lamps, paper = circles on white paper, model = only the trained model "
                         "(a trained model's lights are ALSO used in glow/paper mode)")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--image", default=None)
    ap.add_argument("--lite", action="store_true",
                    help="lighter for slow laptops: 640x480 camera, smaller detector, 8 checks/s")
    a = ap.parse_args()
    cfg = load_config()
    if a.lights:
        cfg["light_mode"] = a.lights
    print("Traffic lights:", cfg["light_mode"])

    if a.image:                                       # ---- one photo ----
        frame = cv2.imread(a.image)
        if frame is None:
            sys.exit("Cannot read " + a.image)
        det = Detector(a.model, cfg)
        dets = det.run(frame)
        lights, lanes, brain = LightFinder(cfg), LaneFinder(cfg, a.tape, a.follow), Brain(cfg, a.tape)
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
        cfg.update({"width": 640, "height": 480, "yolo_size": 416, "det_max_rate": 8})
        print("LITE mode: 640x480 camera, detector 416 px, 8 checks per second")
    t_start = time.time()
    print("[1/3] Opening camera ...")
    cam = Camera(a.cam, cfg)
    if a.calibrate:
        calibrate(cam, cfg)
        cam.close()
        return

    print(f"[2/3] Loading detector (can take 10-20 s the first time) ... ({time.time() - t_start:.0f} s)")
    det = Detector(a.model, cfg, cam)
    lights, lanes, brain = LightFinder(cfg), LaneFinder(cfg, a.tape, a.follow), Brain(cfg, a.tape)
    print(f"[3/3] Connecting to the Arduino ... ({time.time() - t_start:.0f} s)")
    robot = Robot(a.port, a.dry_run)
    print(f"Ready after {time.time() - t_start:.0f} s - the video window opens now.")
    slow_warned = 0.0
    pending_key = None
    paused, manual, manual_lr, show_debug = True, False, (0, 0), False
    t_prev, fps, last_reason, last_stamp = time.time(), 0.0, "", 0.0
    print("Started PAUSED - click the video window and press SPACE to drive.")
    print("Keys: SPACE go/pause   ESC emergency stop   + / - speed   M manual   V debug   Q quit")
    try:
        while True:
            frame, stamp = cam.read()
            if frame is None or stamp == last_stamp:
                time.sleep(0.003)
                if frame is None:
                    continue
                if stamp == last_stamp:
                    robot.send(brain.l, brain.r)          # keep the Arduino watchdog fed
                    k = cv2.waitKey(1) & 0xFF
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
            l, r, why = brain.decide(frame.shape, dets, light, lane, now)
            # Distance sensor: the Arduino's last-moment crash guard works ON ITS OWN. This program only shows it.
            dist = robot.distance()
            if det.model is not None and not fresh:
                l, r, why = 0, 0, "STOP: object detector too slow / frozen"
            if paused:
                l, r, why = 0, 0, "PAUSED - press SPACE to drive (would do: " + why + ")"
            if manual:
                l, r = manual_lr
                why = "MANUAL - W A S D, X = stop, M = back to auto"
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
                    + (f"dist {dist} mm  " if dist is not None else "") + robot.status)
            draw(frame, cfg, dets, cands, light, lane, why, (l, r), mode, info)
            if not a.dry_run:                                     # distance sensor, big and separate
                Hh = frame.shape[0]
                if dist is None:
                    dtxt, dcol = "distance: --", (150, 150, 150)
                elif robot.guard_active():
                    dtxt, dcol = f"distance: {dist / 10:.0f} cm  CRASH GUARD", (0, 0, 255)
                else:
                    dtxt, dcol = f"distance: {dist / 10:.0f} cm", (200, 200, 200)
                cv2.rectangle(frame, (0, Hh - 24), (260, Hh), (0, 0, 0), -1)
                cv2.putText(frame, dtxt, (6, Hh - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.5, dcol, 1)
            if show_debug:
                for (x, y, bw, bh), rj in lights.rejected:
                    cv2.rectangle(frame, (x - 3, y - 3), (x + bw + 3, y + bh + 3), (150, 150, 150), 1)
                    cv2.putText(frame, rj, (x, y + bh + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)
            cv2.imshow("robot camera", frame)
            if show_debug:
                cv2.imshow("debug", debug_view(frame, lanes, cfg))

            k = cv2.waitKey(1) & 0xFF
            if k == 255 and pending_key is not None:
                k = pending_key
            pending_key = None
            if k == ord("q"):
                break
            elif k == 27 or k == 13:                     # ESC / ENTER = emergency stop (pause)
                paused, manual = True, False
                brain.smooth(0, 0, 0)
                robot.send(0, 0, force=True)
                print(time.strftime("%H:%M:%S"), "EMERGENCY STOP (paused) - SPACE to go again")
            elif k == ord(" "):
                paused = not paused
                brain.lane_seen = time.time()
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
        cv2.destroyAllWindows()
        print("stopped")


if __name__ == "__main__":
    main()
