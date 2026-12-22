"""
train_yolo.py - teach the detector YOUR dog and YOUR paper traffic lights.

  1.  py -3.12 take_photos.py     (~250 photos from the ROBOT's camera)
  2.  py -3.12 label_photos.py    (boxes: 1 dog, 2 red, 3 yellow, 4 green circle, 5 stop)
  3.  py -3.12 train_yolo.py      (1-2 hours on a laptop - leave it plugged in)
  4.  vision_drive.py uses best.pt automatically.

The finished model is copied to best.pt next to this file (the old one is kept as best_old.pt).
"""
import argparse
import glob
import os
import shutil

from ultralytics import YOLO

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    os.chdir(HERE)

    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=os.path.join("train_data", "data.yaml"))
    ap.add_argument("--epochs", type=int, default=100)
    ap.add_argument("--size", type=int, default=640)      # same as yolo_size in vision_drive.py
    ap.add_argument("--batch", type=int, default=8)
    a = ap.parse_args()

    if not os.path.exists(a.data):
        raise SystemExit(f"{a.data} not found - run label_photos.py first")
    root = os.path.dirname(a.data)
    # the folder may have moved (other laptop, the Pi, a new zip): point data.yaml at THIS folder
    lines = open(a.data).read().splitlines()
    lines = [f"path: {os.path.abspath(root)}" if ln.startswith("path:") else ln for ln in lines]
    open(a.data, "w").write("\n".join(lines) + "\n")
    n_train = len(glob.glob(os.path.join(root, "images", "train", "*")))
    n_val = len(glob.glob(os.path.join(root, "images", "val", "*")))
    counts = [0] * 5
    for f in glob.glob(os.path.join(root, "labels", "*", "*.txt")):
        for line in open(f):
            if line.strip():
                c = int(line.split()[0])
                if 0 <= c < 5:
                    counts[c] += 1
    print(f"Training on {n_train} photos, checking on {n_val}")
    print("Boxes:  dog {}   red {}   yellow {}   green {}   stop {}".format(*counts))
    if n_train < 100:
        print("!! Fewer than 100 photos - it will work poorly. 200-300 is good.")
    for name, c in zip(("dog", "red", "yellow", "green"), counts):
        if 0 < c < 25:
            print(f"!! only {c} '{name}' boxes - aim for 30+ (more photos of it)")
    if n_val == 0:
        raise SystemExit("No check photos yet - label a few more photos (about 1 in 7 goes to the check set).")

    if os.path.exists("/proc/device-tree/model") and "raspberry" in open("/proc/device-tree/model").read().lower():
        print("!! Training on the Raspberry Pi takes MANY hours. Better: copy the folder to the laptop and run "
              "6_TRAIN.bat there, then copy best.pt back and run SPEED_UP_MODEL.sh.")
    model = YOLO("yolov8n.pt")                      # start from the small pre-trained model (already knows dogs)
    model.train(data=os.path.abspath(a.data), epochs=a.epochs, imgsz=a.size, batch=a.batch, patience=25,
                hsv_h=0.005,                        # keep colours (red must stay red!)
                hsv_s=0.5, hsv_v=0.5,               # brighter / darker / paler rooms
                degrees=5, translate=0.1, scale=0.5, fliplr=0.5, mosaic=1.0, workers=2,
                project=os.path.join(HERE, "runs"), name="train", exist_ok=True)

    best = str(getattr(getattr(model, "trainer", None), "best", "") or "")
    if not os.path.exists(best):
        found = sorted(glob.glob(os.path.join(HERE, "runs", "**", "best.pt"), recursive=True)
                       + glob.glob(os.path.join(os.path.expanduser("~"), "runs", "**", "best.pt"), recursive=True),
                       key=os.path.getmtime)
        if not found:
            raise SystemExit("Training finished but best.pt was not found - send a screenshot of the last lines.")
        best = found[-1]
    print("Model found at:", best)
    if os.path.exists("best.pt"):
        shutil.copy("best.pt", "best_old.pt")
    shutil.copy(best, "best.pt")
    print("\nDone! Saved as best.pt (vision_drive.py uses it automatically).")


# Windows starts helper processes that re-read this file: the guard stops them from starting training again
if __name__ == "__main__":
    main()
