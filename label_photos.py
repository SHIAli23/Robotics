"""
label_photos.py - draw boxes around the dog and the traffic-light circles in your photos,
so the detector can learn them. No website or account needed.

  py -3.12 label_photos.py          (or double-click 5_LABEL_PHOTOS.bat)

IN THE WINDOW
  1..5         what you are marking:  1 dog   2 red_light   3 yellow_light   4 green_light   5 stop
  mouse drag   draw a box: dog = whole dog, tight.  light = just the COLOURED CIRCLE that is showing.
  U            undo last box
  SPACE / N    save this photo and go to the next one
  E            "nothing in this photo" (empty scenes are important too!)
  B            back one photo
  Q            quit (everything saved so far is kept - you can continue later)

The result is the folder "train_data" with data.yaml. Then run:  py -3.12 train_yolo.py
"""
import glob
import os
import shutil
import zlib

import cv2

CLASSES = ["dog", "red_light", "yellow_light", "green_light", "stop"]
COLORS = [(0, 0, 255), (0, 0, 200), (0, 200, 255), (0, 180, 0), (255, 0, 255)]
SRC, OUT = "train_photos", "train_data"
MAX_W = 1100                     # big photos are shown smaller so they fit on the screen


def split_of(name):
    return "val" if zlib.crc32(name.encode()) % 100 < 15 else "train"     # 15 % for checking


def label_path(name):
    return os.path.join(OUT, "labels", split_of(name), os.path.splitext(name)[0] + ".txt")


def load_boxes(name, w, h):
    p = label_path(name)
    boxes = []
    if os.path.exists(p):
        for line in open(p):
            parts = line.split()
            if len(parts) == 5:
                c, cx, cy, bw, bh = int(parts[0]), *map(float, parts[1:])
                boxes.append((c, int((cx - bw / 2) * w), int((cy - bh / 2) * h), int((cx + bw / 2) * w), int((cy + bh / 2) * h)))
    return boxes


def save(name, img_path, boxes, w, h):
    sp = split_of(name)
    for sub in ("images", "labels"):
        os.makedirs(os.path.join(OUT, sub, sp), exist_ok=True)
    shutil.copy(img_path, os.path.join(OUT, "images", sp, name))
    with open(label_path(name), "w") as f:
        for c, x1, y1, x2, y2 in boxes:
            x1, x2 = sorted((max(0, x1), min(w, x2)))
            y1, y2 = sorted((max(0, y1), min(h, y2)))
            if x2 - x1 < 3 or y2 - y1 < 3:
                continue
            f.write(f"{c} {(x1 + x2) / 2 / w:.6f} {(y1 + y2) / 2 / h:.6f} {(x2 - x1) / w:.6f} {(y2 - y1) / h:.6f}\n")
    with open(os.path.join(OUT, "data.yaml"), "w") as f:
        f.write(f"path: {os.path.abspath(OUT)}\ntrain: images/train\nval: images/val\n")
        f.write("names:\n" + "".join(f"  {i}: {n}\n" for i, n in enumerate(CLASSES)))


def main():
    files = sorted(glob.glob(os.path.join(SRC, "*.jpg")) + glob.glob(os.path.join(SRC, "*.png")))
    if not files:
        print(f"No photos in '{SRC}'. Take some first:  py -3.12 take_photos.py")
        return
    done = sum(os.path.exists(label_path(os.path.basename(f))) for f in files)
    i = next((k for k, f in enumerate(files) if not os.path.exists(label_path(os.path.basename(f)))), 0)
    cls, st = 0, {"drag": None, "cur": None}

    view = {"s": 1.0}

    def mouse(ev, x, y, flags, param):
        x, y = int(x / view["s"]), int(y / view["s"])
        if ev == cv2.EVENT_LBUTTONDOWN:
            st["drag"], st["cur"] = (x, y), (x, y)
        elif ev == cv2.EVENT_MOUSEMOVE and st["drag"]:
            st["cur"] = (x, y)
        elif ev == cv2.EVENT_LBUTTONUP and st["drag"]:
            x0, y0 = st["drag"]
            if abs(x - x0) > 4 and abs(y - y0) > 4:
                boxes.append((cls, min(x0, x), min(y0, y), max(x0, x), max(y0, y)))
            st["drag"] = None

    cv2.namedWindow("label")
    cv2.setMouseCallback("label", mouse)
    while 0 <= i < len(files):
        path = files[i]
        name = os.path.basename(path)
        img = cv2.imread(path)
        h, w = img.shape[:2]
        boxes = load_boxes(name, w, h)
        view["s"] = min(1.0, MAX_W / float(w))
        while True:
            show = img.copy()
            for c, x1, y1, x2, y2 in boxes:
                cv2.rectangle(show, (x1, y1), (x2, y2), COLORS[c], 2)
                cv2.putText(show, CLASSES[c], (x1, max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLORS[c], 2)
            if st["drag"]:
                cv2.rectangle(show, st["drag"], st["cur"], COLORS[cls], 1)
            if view["s"] < 1.0:
                show = cv2.resize(show, None, fx=view["s"], fy=view["s"], interpolation=cv2.INTER_AREA)
            sw = show.shape[1]
            cv2.rectangle(show, (0, 0), (sw, 44), (0, 0, 0), -1)
            cv2.putText(show, f"{i + 1}/{len(files)}   marking: {cls + 1} = {CLASSES[cls]}", (6, 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLORS[cls] if cls else (80, 80, 255), 2)
            cv2.putText(show, f"1 dog 2 red 3 yellow 4 green 5 stop | drag box | U undo | SPACE save+next | "
                              f"E empty | B back | Q quit   done: {done}", (6, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
            cv2.imshow("label", show)
            k = cv2.waitKey(20) & 0xFF
            if k in (ord("1"), ord("2"), ord("3"), ord("4"), ord("5")):
                cls = k - ord("1")
            elif k == ord("u") and boxes:
                boxes.pop()
            elif k in (ord(" "), ord("n"), ord("e")):
                if k == ord("e"):
                    boxes = []
                new = not os.path.exists(label_path(name))
                save(name, path, boxes, w, h)
                done += 1 if new else 0
                i += 1
                break
            elif k == ord("b"):
                i = max(0, i - 1)
                break
            elif k == ord("q"):
                i = -1
                break
    cv2.destroyAllWindows()
    print(f"Labelled {done} photos. Dataset: {os.path.abspath(OUT)}")
    print("Next:  py -3.12 train_yolo.py")


if __name__ == "__main__":
    main()
