"""
sensor_check.py - checks BOTH sensors on the Arduino (robot_vision.ino v8) live, big on the screen.
The wheels do NOT move.

  Pi:     bash 8_SENSOR_CHECK.sh          (or double-click it / the desktop icon)
  laptop: double-click SENSOR_CHECK.bat
  by hand: python3 sensor_check.py [--port /dev/ttyUSB0 | COM5]

WHAT TO TRY (each line turns green when it worked)
  1. distance:  hold your hand 10 cm in front of the distance sensor  -> about 10 cm
  2. gyro:      turn the robot LEFT by hand (seen from above)         -> "turned" goes UP (+)
                 (goes DOWN instead? set HEADING_FLIP = true in robot_vision.ino and upload again)
  3. tilt:      tip the robot onto its side                           -> tilt goes towards 90
  Z = set "turned" back to 0      Q = quit
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    import serial
except ImportError:
    sys.exit("pyserial missing - run the install (0_INSTALL_PI.sh on the Pi, 0_INSTALL.bat on the laptop)")
from vision_drive import find_arduino_port, open_arduino

ap = argparse.ArgumentParser()
ap.add_argument("--port", default="auto")
a = ap.parse_args()
port = find_arduino_port(a.port)
if port is None:
    sys.exit("!! Arduino not found - is its USB cable plugged in?")
try:
    ser = open_arduino(port, timeout=0)
except Exception as e:
    m = str(e)
    if "denied" in m.lower() or "busy" in m.lower():
        sys.exit(f"!! {port} is busy or not allowed - close the Arduino IDE / robot program."
                 "\n   On the Pi the first time: run 0_INSTALL_PI.sh, then restart the Pi.")
    sys.exit(f"!! cannot open {port}: {e}")
print("Opened", port, "- the Arduino restarts (keep the robot STILL for 3 s: the gyro measures its zero point)")

dist, guard, gyro = None, False, None
dist_t = gyro_t = 0.0
msgs = []
done = {"distance": False, "left": False, "tilt": False}
version = None
rx = b""
t_open = rx_t = time.time()
last_s = 0.0
while True:
    if time.time() - last_s > 0.1:                      # keep the wheels stopped
        try:
            ser.write(b"S\n")
        except Exception:
            pass
        last_s = time.time()
    try:
        new = ser.read(ser.in_waiting or 0)
    except Exception as e:
        sys.exit(f"!! USB link lost: {e}\n   The Arduino disappeared from USB: cable / USB port / short circuit.")
    if new:
        rx_t = time.time()
    elif time.time() - rx_t > 6 and hasattr(ser, "reopen"):      # Pi: port open but nothing arrives -> open again
        msgs = (msgs + [(time.strftime("%H:%M:%S"), "Arduino went QUIET - opening the port again")])[-6:]
        print(*msgs[-1])
        try:
            ser.reopen(dtr=not ser.dtr)
        except Exception as e:
            sys.exit(f"!! cannot open {port} again: {e}")
        rx_t = time.time()
    rx = (rx + new)[-4096:]
    *lines, rx = rx.split(b"\n")
    for ln in lines:
        t = ln.decode(errors="replace").strip()
        p = t.split()
        if len(p) in (2, 3) and p[0] == "D" and p[1].lstrip("-").isdigit():
            d = int(p[1])
            dist, guard, dist_t = (d if d > 0 else None), (len(p) == 3 and p[2] == "1"), time.time()
            if dist is not None and 60 <= dist <= 160:
                done["distance"] = True
        elif len(p) == 4 and p[0] == "I" and all(x.lstrip("-").isdigit() for x in p[1:]):
            gyro = (int(p[1]) / 10.0, int(p[2]) / 10.0, int(p[3]))
            gyro_t = time.time()
            if gyro[0] > 30:
                done["left"] = True
            if gyro[2] > 60:
                done["tilt"] = True
        elif t:
            if "STARTING" in t:
                version = t.replace("STARTING", "").strip()
            msgs.append((time.strftime("%H:%M:%S"), t))
            msgs = msgs[-6:]
            print(time.strftime("%H:%M:%S"), t)

    W, H = 900, 560
    img = np.full((H, W, 3), 25, np.uint8)
    cv2.rectangle(img, (0, 0), (W, 50), (0, 0, 0), -1)
    cv2.putText(img, f"SENSOR CHECK   {port}   {version or ''}", (14, 33), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    now = time.time()
    # ---- distance ----
    fresh_d = now - dist_t < 1.0
    if not fresh_d:
        txt, col = ("waiting ..." if now - t_open < 5 else "NO DATA - wrong Arduino code? (upload robot_vision.ino v8)"), (0, 0, 255)
    elif dist is None:
        txt, col = "--  (sensor not answering: VIN 5V / GND / SDA / SCL)", (0, 0, 255)
    else:
        txt, col = f"{dist / 10:.1f} cm" + ("   CRASH GUARD BRAKING" if guard else ""), ((0, 0, 255) if guard else (0, 220, 0))
    cv2.putText(img, "DISTANCE (VL53L1X)", (14, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
    cv2.putText(img, txt, (14, 140), cv2.FONT_HERSHEY_SIMPLEX, 1.2 if dist is not None else 0.7, col, 3 if dist is not None else 2)
    # ---- gyro ----
    cv2.putText(img, "GYRO (MPU-6050)", (14, 200), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
    if gyro is None or now - gyro_t > 1.0:
        g = "waiting ..." if now - t_open < 6 else "NO GYRO DATA - VCC 5V / GND / SDA / SCL, or USE_IMU 0 in the code"
        cv2.putText(img, g, (14, 245), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    else:
        h, rate, tilt = gyro
        cv2.putText(img, f"turned {h:+.0f} deg   turning {rate:+.0f} deg/s   tilt {tilt} deg", (14, 245),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.85, (0, 220, 0) if tilt < 35 else (0, 0, 255), 2)
        cx, cy, R = W - 110, 140, 70                    # little compass: arrow = where the robot points now
        cv2.circle(img, (cx, cy), R, (90, 90, 90), 2)
        ang = np.radians(h)
        tip = (int(cx - R * np.sin(ang)), int(cy - R * np.cos(ang)))
        cv2.arrowedLine(img, (cx, cy), tip, (0, 220, 220), 3, tipLength=0.25)
        cv2.putText(img, "start", (cx - 22, cy - R - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 150, 150), 1)
    # ---- checklist ----
    y = 300
    for key, label in (("distance", "1. hand ~10 cm in front of the distance sensor"),
                       ("left", "2. turn the robot LEFT by hand -> 'turned' goes UP"),
                       ("tilt", "3. tip the robot onto its side -> tilt near 90")):
        ok = done[key]
        cv2.putText(img, ("[OK] " if ok else "[  ] ") + label, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                    (0, 220, 0) if ok else (200, 200, 200), 2)
        y += 34
    if gyro is not None and gyro[0] < -30 and not done["left"]:
        cv2.putText(img, "turned LEFT but it went DOWN?  -> HEADING_FLIP = true in robot_vision.ino", (14, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 1)
    y = H - 20 - 22 * len(msgs)
    for ts, m in msgs:
        cv2.putText(img, f"{ts}  {m[:80]}", (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (170, 170, 170), 1)
        y += 22
    cv2.putText(img, "Z = turned back to 0     Q = quit", (W - 330, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    cv2.imshow("sensor check", img)
    k = cv2.waitKey(30) & 0xFF
    if k in (ord("q"), 27):
        break
    if k == ord("z"):
        ser.write(b"Z\n")
try:
    ser.write(b"S\n")
    ser.close()
except Exception:
    pass
cv2.destroyAllWindows()
