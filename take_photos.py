"""
take_photos.py - collect training photos with the ROBOT's webcam (dog + paper traffic lights).

  Pi:     bash 4_TAKE_PHOTOS.sh         (ribbon camera - photos look exactly like what the robot sees)
  laptop: double-click 4_TAKE_PHOTOS.bat   (--cam 1 if it opens the laptop's own camera)

NEW CAMERA? Keep the old photos (train_photos / train_data) and ADD ~80-120 photos with the new camera
(dog + each card colour + empty track), label them, train again (on the laptop - much faster).

KEYS (click the window first)
  SPACE   take one photo
  A       AUTO mode on/off: takes a photo every 0.7 s - move the dog / card / robot slowly meanwhile
  Q       quit

What to photograph (~250 photos):
  * dog alone: near (15 cm) and far (1 m), left / middle / right, facing different ways  (~100)
  * card with ONLY red / ONLY yellow / ONLY green showing, near and far, slightly tilted   (~30 each)
  * dog AND card together                                                                (~20)
  * nothing special - just the track / room                                              (~30)
  * different light: lamp on / off, daylight, curtains                                    (mix them in)
"""
import argparse
import os
import sys
import time

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import vision_drive as vd

ap = argparse.ArgumentParser()
ap.add_argument("--cam", default="auto")
ap.add_argument("--out", default=os.path.join(HERE, "train_photos"))
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
cfg = vd.load_config()
vd.apply_camera_and_pi(cfg)
if vd.ON_PI:
    cfg["width"], cfg["height"] = 1280, 960          # photos sharper than the driving picture (same 4:3 view)
else:
    cfg["width"], cfg["height"] = 1280, 720
cam = vd.Camera(a.cam, cfg)                          # same turning / fish-eye straightening as when driving
n = len([f for f in os.listdir(a.out) if f.lower().endswith((".jpg", ".png"))])
auto, last, last_stamp = False, 0.0, 0.0
flash = 0
prefix = "pi" if vd.ON_PI else "img"
while True:
    frame, stamp = cam.read_full()
    if frame is None or stamp == last_stamp:
        time.sleep(0.01)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
        continue
    last_stamp = stamp
    now = time.time()
    take = False
    k = cv2.waitKey(1) & 0xFF
    if k == ord(" "):
        take = True
    elif k == ord("a"):
        auto = not auto
    elif k == ord("q"):
        break
    if auto and now - last > 0.7:
        take = True
    if take:
        cv2.imwrite(os.path.join(a.out, f"{prefix}_{int(now * 1000)}.jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
        n, last, flash = n + 1, now, 3
    sw = 960 if not vd.ON_PI else 800
    show = cv2.resize(frame, (sw, int(sw * frame.shape[0] / frame.shape[1])))
    if flash:
        cv2.rectangle(show, (0, 0), (show.shape[1] - 1, show.shape[0] - 1), (255, 255, 255), 8)
        flash -= 1
    cv2.rectangle(show, (0, 0), (show.shape[1], 34), (0, 0, 0), -1)
    cv2.putText(show, f"saved: {n}   {frame.shape[1]}x{frame.shape[0]}   SPACE photo   A auto: {'ON' if auto else 'off'}   Q quit",
                (8, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0) if not auto else (0, 200, 255), 2)
    cv2.imshow("take photos", show)
cam.close()
cv2.destroyAllWindows()
print(f"{n} photos in '{a.out}'. Next: label them (5_LABEL_PHOTOS)")
