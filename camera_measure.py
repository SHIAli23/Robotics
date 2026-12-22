"""
camera_measure.py - measure the NEW camera once (wide-angle ribbon camera on the Pi, or any webcam).
The road finder turns picture points into floor positions, so it must know how WIDE the camera sees,
whether the lens is a FISH-EYE (bends straight lines), and whether the camera is mounted upside down.

  Pi:     bash CAMERA_MEASURE.sh      (asks for the camera height first)
  laptop: double-click CAMERA_MEASURE.bat
  by hand: python3 camera_measure.py --width-cm 28 --dist-cm 30 [--height-cm 10.5] [--cam pi]

HOW
  1. Stand something with straight edges and a known width (a book, a ruler, an A4 sheet = 21 cm wide)
     straight in front of the camera, IN THE MIDDLE of the picture, at a known distance (lens -> object).
  2. R = turn the picture 180 deg if it is upside down.
  3. Click the LEFT edge of the object, then the RIGHT edge.
  4. Look at the door frames / table edges near the picture's sides:
        straight           -> press N (normal lens)
        bent like a barrel -> press F (fish-eye lens; the picture is straightened - check it looks straight now)
  5. S = save (vision_config_pi.json on the Pi, vision_config.json on the laptop)     Q = quit
After that: drive on the straight part of the track and press T to save the camera's down-angle.
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vision_drive as vd

ap = argparse.ArgumentParser()
ap.add_argument("--cam", default="auto")
ap.add_argument("--width-cm", type=float, default=21.0, help="width of the object (A4 sheet = 21)")
ap.add_argument("--dist-cm", type=float, default=30.0, help="distance from the lens to the object")
ap.add_argument("--height-cm", type=float, default=None, help="height of the lens above the floor (ruler)")
ap.add_argument("--ahead-cm", type=float, default=None, help="how far the lens is in front of the robot's middle")
a = ap.parse_args()

cfg = vd.load_config()
vd.apply_camera_and_pi(cfg)
cam_cfg = dict(cfg)
cam_cfg["fisheye"] = False                     # measure on the RAW picture; the straightened one is only a preview
cam = vd.Camera(a.cam, cam_cfg)

clicks, result, lens = [], None, ("fisheye" if cfg.get("fisheye") else "normal")
undist_hfov = cfg.get("undistort_hfov_deg", 90)
state = {"click": None}


def on_mouse(ev, x, y, flags, param):
    if ev == cv2.EVENT_LBUTTONDOWN:
        state["click"] = (x, y)


cv2.namedWindow("camera measure")
cv2.setMouseCallback("camera measure", on_mouse)
holder = type("H", (), {"maps": None})()
saved_msg, saved_t = "", 0.0
while True:
    raw, _ = cam.read_full()
    if raw is None:
        time.sleep(0.02)
        continue
    H, W = raw.shape[:2]
    showing_raw = not (lens == "fisheye" and result is not None)
    if state["click"] is not None and showing_raw:
        clicks = [state["click"][0]] if len(clicks) >= 2 else clicks + [state["click"][0]]
        if len(clicks) == 1:
            result = None
        if len(clicks) == 2:
            p = abs(clicks[1] - clicks[0]) / 2.0                     # half the object's width in pixels
            half = math.atan((a.width_cm / 2.0) / a.dist_cm)          # half the object's width as an angle
            f_pin = p / math.tan(half)
            hfov_normal = math.degrees(2 * math.atan((W / 2.0) / f_pin))
            f_fish = p / half
            hfov_fish = math.degrees((W / 2.0) / f_fish * 2)
            result = (hfov_normal, hfov_fish)
            print(f"measured: normal lens {hfov_normal:.0f} deg wide  |  fish-eye lens {hfov_fish:.0f} deg wide")
    state["click"] = None
    show = raw
    if lens == "fisheye" and result is not None:
        tmp = dict(cfg, fisheye=True, lens_hfov_deg=result[1], undistort_hfov_deg=undist_hfov)
        show = vd.fix_picture(raw, tmp, holder)
    show = show.copy()
    if lens == "fisheye" and result is not None:
        for gx in range(0, W, W // 8):                                 # grid: compare with real straight edges
            cv2.line(show, (gx, 0), (gx, H), (0, 255, 255), 1)
        for gy in range(0, H, H // 6):
            cv2.line(show, (0, gy), (W, gy), (0, 255, 255), 1)
    else:
        cv2.line(show, (W // 2, 0), (W // 2, H), (255, 255, 0), 1)     # the object must be in the middle
        for x in clicks:
            cv2.line(show, (x, 0), (x, H), (0, 0, 255), 2)
    cv2.rectangle(show, (0, 0), (W, 70), (0, 0, 0), -1)
    if result is None:
        top = f"Object {a.width_cm:g} cm wide, {a.dist_cm:g} cm away, in the MIDDLE. Click its LEFT edge, then RIGHT edge"
    else:
        top = f"normal lens: {result[0]:.0f} deg    fish-eye: {result[1]:.0f} deg    now: {lens.upper()}   (N / F)"
    cv2.putText(show, top, (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    cv2.putText(show, "R turn 180   C clear clicks   N normal   F fish-eye   [ ] straightened width   S save   Q quit",
                (6, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    if lens == "fisheye" and result is not None:
        cv2.putText(show, f"straightened picture {undist_hfov} deg wide - edges should look STRAIGHT now", (6, 64),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    if saved_msg and time.time() - saved_t < 4:
        cv2.putText(show, saved_msg, (6, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    cv2.imshow("camera measure", show)
    k = cv2.waitKey(1) & 0xFF
    if k == ord("q") or k == 27:
        break
    elif k == ord("r"):
        cam.cfg["flip_camera"] = not cam.cfg.get("flip_camera", False)
        clicks, result = [], None
    elif k == ord("c"):
        clicks, result = [], None
    elif k == ord("n"):
        lens = "normal"
    elif k == ord("f"):
        lens = "fisheye"
    elif k == ord("["):
        undist_hfov = max(60, undist_hfov - 5)
    elif k == ord("]"):
        undist_hfov = min(130, undist_hfov + 5)
    elif k == ord("s"):
        if result is None:
            saved_msg, saved_t = "measure first: click the left and right edge", time.time()
            continue
        out = vd.load_config()
        out["config_version"] = vd.DEFAULTS["config_version"]
        out["flip_camera"] = bool(cam.cfg.get("flip_camera", False))
        if lens == "fisheye":
            out.update(fisheye=True, lens_hfov_deg=round(result[1], 1), undistort_hfov_deg=undist_hfov,
                       cam_hfov_deg=undist_hfov)
        else:
            out.update(fisheye=False, cam_hfov_deg=round(result[0], 1))
        if a.height_cm:
            out["cam_height_mm"] = round(a.height_cm * 10)
        if a.ahead_cm is not None:
            out["cam_ahead_mm"] = round(a.ahead_cm * 10)
        vd.save_config(out)
        saved_msg, saved_t = f"SAVED: {lens} lens, view {out['cam_hfov_deg']} deg, height {out['cam_height_mm']} mm", time.time()
        print(saved_msg)
cam.close()
cv2.destroyAllWindows()
