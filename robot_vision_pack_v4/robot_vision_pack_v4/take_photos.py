"""
take_photos.py - collect training photos with the ROBOT's webcam (dog + paper traffic lights).

  py -3.12 take_photos.py          (or double-click 4_TAKE_PHOTOS.bat)
  py -3.12 take_photos.py --cam 1  (if it opens the laptop camera)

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

ap = argparse.ArgumentParser()
ap.add_argument("--cam", type=int, default=0)
ap.add_argument("--out", default="train_photos")
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
cap = cv2.VideoCapture(a.cam, cv2.CAP_DSHOW) if sys.platform.startswith("win") else cv2.VideoCapture(a.cam)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
cap.set(cv2.CAP_PROP_AUTOFOCUS, 1)
n = len([f for f in os.listdir(a.out) if f.lower().endswith((".jpg", ".png"))])
auto, last = False, 0.0
flash = 0
while True:
    ok, frame = cap.read()
    if not ok:
        sys.exit("Camera not found. Try --cam 1")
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
        cv2.imwrite(os.path.join(a.out, f"img_{int(now * 1000)}.jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
        n, last, flash = n + 1, now, 3
    show = cv2.resize(frame, (960, int(960 * frame.shape[0] / frame.shape[1])))
    if flash:
        cv2.rectangle(show, (0, 0), (show.shape[1] - 1, show.shape[0] - 1), (255, 255, 255), 8)
        flash -= 1
    cv2.rectangle(show, (0, 0), (show.shape[1], 34), (0, 0, 0), -1)
    cv2.putText(show, f"saved: {n}   {frame.shape[1]}x{frame.shape[0]}   SPACE photo   A auto: {'ON' if auto else 'off'}   Q quit",
                (8, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0) if not auto else (0, 200, 255), 2)
    cv2.imshow("take photos", show)
cap.release()
cv2.destroyAllWindows()
print(f"{n} photos in '{a.out}'. Next: py -3.12 label_photos.py")
