"""
sensor_view.py - shows what sensor_only.ino is doing, big on the laptop screen (for presenting).

  py -3.12 sensor_view.py --port COM5      (or double-click 8_SENSOR_VIEW.bat)

The robot drives by itself (sensor_only.ino must be uploaded). This window only SHOWS the distance and
what the robot is doing. Opening it restarts the Arduino (3 s countdown, then the robot drives).
SPACE = stop / go     ESC = stop     Q = stop the robot and close the window.
"""
import argparse
import collections
import re
import sys
import time

import cv2
import numpy as np

try:
    import serial
except ImportError:
    sys.exit("pyserial missing - run 0_INSTALL.bat")

ap = argparse.ArgumentParser()
ap.add_argument("--port", default="auto")
a = ap.parse_args()
if a.port.lower() == "auto":
    import os
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from vision_drive import find_arduino_port
    a.port = find_arduino_port("auto") or sys.exit("!! Arduino not found - plug its USB cable in.")
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vision_drive import open_arduino
try:
    ser = open_arduino(a.port, timeout=0, check=False)
except Exception as e:
    if "denied" in str(e).lower():
        sys.exit(f"!! {a.port} is busy - close the Arduino IDE / Serial Monitor first.")
    sys.exit(f"!! cannot open {a.port}: {e}  (check PORT in SETTINGS.bat)")

dist, status, scol = None, "starting (3 s) ...", (200, 200, 200)
paused = False
free = False            # sensor answers but nothing within ~1.3 m
sensor_ok = None        # True / False / None (unknown yet)
last_line = 0.0
STOP_CM = 11.0          # same as the robot's stop distance (GAP_MM + CAMERA_AHEAD_MM + 20 in sensor_only.ino)
hist = collections.deque(maxlen=300)
rx = b""
COLORS = [("OBSTACLE", (0, 0, 255)), ("backing", (0, 165, 255)), ("turning", (0, 200, 255)),
          ("free", (0, 210, 0)), ("driving", (0, 210, 0)), ("NO SENSOR", (0, 0, 200)), ("NOT FOUND", (0, 0, 200)), ("LOST", (0, 0, 255)), ("STOPPED by", (0, 0, 255)), ("GO", (0, 210, 0))]
while True:
    rx = (rx + ser.read(ser.in_waiting or 0))[-2048:]
    *lines, rx = rx.split(b"\n")
    for ln in lines:
        t = ln.decode(errors="replace").strip()
        last_line = time.time()
        m = re.match(r"distance:\s*([\d.]+)", t)
        if m:
            dist, free, sensor_ok = float(m.group(1)), False, True
            hist.append((time.time(), dist))
        elif t.startswith("distance") and "free" in t:
            dist, free, sensor_ok = None, True, True
            hist.append((time.time(), 130.0))
        elif t.startswith("distance"):
            dist, free = None, False
            sensor_ok = False
        elif t:
            if "LOST" in t or "NOT FOUND" in t:
                sensor_ok = False
            elif "SENSOR OK" in t:
                sensor_ok = True
            status = t
            scol = next((c for k, c in COLORS if k.lower() in t.lower()), (220, 220, 220))
            print(time.strftime("%H:%M:%S"), t)
    W, H = 900, 480
    img = np.full((H, W, 3), 25, np.uint8)
    cv2.rectangle(img, (0, 0), (W, 70), (0, 0, 0), -1)
    cv2.putText(img, "DISTANCE SENSOR ROBOT", (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.putText(img, status[:52], (16, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.75, scol, 2)
    col = (150, 150, 150) if dist is None else (0, 0, 255) if dist < STOP_CM else (0, 200, 255) if dist < STOP_CM + 15 else (0, 220, 0)
    if free:
        big, col = "free", (0, 220, 0)
    elif dist is None:
        big = "--"
    else:
        big = f"{dist:.1f} cm"
    cv2.putText(img, big, (16, 200), cv2.FONT_HERSHEY_SIMPLEX, 2.6, col, 6)
    # sensor connection light (for the loose wires)
    quiet = time.time() - last_line > 1.0
    if quiet:
        ltxt, lcol = "NO DATA - USB / program?", (0, 0, 255)
    elif sensor_ok is False:
        ltxt, lcol = "SENSOR LOST - press the wires", (0, 0, 255)
    elif sensor_ok:
        ltxt, lcol = "sensor connected", (0, 200, 0)
    else:
        ltxt, lcol = "waiting for sensor ...", (160, 160, 160)
    cv2.circle(img, (W - 300, 110), 12, lcol, -1)
    cv2.putText(img, ltxt, (W - 280, 116), cv2.FONT_HERSHEY_SIMPLEX, 0.55, lcol, 2)
    gx, gy, gw, gh = 16, 260, W - 32, 170
    cv2.rectangle(img, (gx, gy), (gx + gw, gy + gh), (60, 60, 60), 1)
    ymap = lambda cm: int(gy + gh - gh * min(cm, 100) / 100)
    cv2.line(img, (gx, ymap(STOP_CM)), (gx + gw, ymap(STOP_CM)), (0, 0, 160), 1)
    cv2.putText(img, f"stop {STOP_CM:.0f} cm", (gx + 6, ymap(STOP_CM) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 200), 1)
    now = time.time()
    pts = [(int(gx + gw - (now - t) / 15.0 * gw), ymap(v)) for t, v in hist if now - t < 15]
    if len(pts) > 1:
        cv2.polylines(img, [np.array(pts, np.int32)], False, (0, 220, 220), 2)
    cv2.putText(img, "last 15 s (0-100 cm)", (gx + 6, gy + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (160, 160, 160), 1)
    cv2.rectangle(img, (W - 250, H - 40), (W - 10, H - 6), (0, 0, 160) if paused else (0, 110, 0), -1)
    cv2.putText(img, "STOPPED - SPACE = go" if paused else "SPACE / ESC = STOP", (W - 240, H - 16),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    cv2.putText(img, f"{a.port}   Q = stop + close", (16, H - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    cv2.imshow("distance sensor", img)
    k = cv2.waitKey(30) & 0xFF
    if k == ord("q"):
        break
    if k == 27 or (k == ord(" ") and not paused):              # ESC or SPACE -> STOP
        ser.write(b"s\n"); paused = True
    elif k == ord(" ") and paused:                              # SPACE again -> GO
        ser.write(b"g\n"); paused = False
try:
    ser.write(b"s\n")                                          # leave the robot stopped
    ser.flush()
except Exception:
    pass
ser.close()
cv2.destroyAllWindows()
