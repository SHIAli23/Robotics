"""
pedestrian_detector.py - AEGIS-4 Vision
Finds people / human-shaped objects in the camera image. Runs fully offline.

Two engines:
  "yolo"  - YOLOv8n neural network (ultralytics). Much more accurate, also on
            small human figures, partial views, odd angles and bad light.
            Install once:  pip install ultralytics
            The first run downloads yolov8n.pt (6 MB) - after that it works
            offline. Copy yolov8n.pt next to this file for the robot.
  "hog"   - OpenCV's built-in pedestrian detector. Needs nothing extra, but
            only finds upright, full-body, fairly large people. Fallback only.

The detector runs in its own background thread so that lane following
keeps its full frame rate even when the neural network is slow (Pi 5).

Later: train YOLO on photos of the REAL competition pedestrian and the
"senior fake objects" so the robot can tell them apart (rules require it).
Point --model at your trained .pt file.
"""

import os
import threading
import time

import cv2
import numpy as np


class Detection:
    def __init__(self, x1, y1, x2, y2, conf, label="person"):
        self.x1, self.y1, self.x2, self.y2 = int(x1), int(y1), int(x2), int(y2)
        self.conf = float(conf)
        self.label = label

    @property
    def height(self):
        return self.y2 - self.y1


class PedestrianDetector:
    def __init__(self, engine="auto", model_path=None, conf=0.40, img_size=320):
        self.conf = conf
        self.img_size = img_size
        self.engine = None
        self.model = None
        self.person_classes = [0]          # COCO class 0 = person

        if engine in ("auto", "yolo"):
            try:
                from ultralytics import YOLO
                here = os.path.dirname(os.path.abspath(__file__))
                path = model_path or os.path.join(here, "yolov8n.pt")
                if not os.path.exists(path) and model_path is None:
                    path = "yolov8n.pt"    # ultralytics downloads it once
                self.model = YOLO(path)
                names = getattr(self.model, "names", {}) or {}
                # custom model: use classes called "person"/"pedestrian"
                wanted = [i for i, n in names.items()
                          if str(n).lower() in ("person", "pedestrian", "human")]
                if wanted:
                    self.person_classes = wanted
                self.engine = "yolo"
            except Exception as e:
                if engine == "yolo":
                    raise RuntimeError(
                        f"YOLO not available ({e}). Run: pip install ultralytics")
                print(f"[pedestrian] YOLO not available ({e.__class__.__name__}) "
                      "-> using OpenCV HOG fallback. For better results: "
                      "pip install ultralytics")
        if self.engine is None:
            self.hog = cv2.HOGDescriptor()
            self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
            self.engine = "hog"

    def detect(self, bgr):
        if self.engine == "yolo":
            r = self.model.predict(bgr, imgsz=self.img_size, conf=self.conf,
                                   classes=self.person_classes, verbose=False)[0]
            out = []
            for b in r.boxes:
                x1, y1, x2, y2 = b.xyxy[0].tolist()
                out.append(Detection(x1, y1, x2, y2, float(b.conf[0])))
            return out

        # ---- HOG fallback
        h, w = bgr.shape[:2]
        scale = 480.0 / w if w > 480 else 1.0
        small = cv2.resize(bgr, None, fx=scale, fy=scale) if scale != 1.0 else bgr
        rects, weights = self.hog.detectMultiScale(
            small, winStride=(8, 8), padding=(8, 8), scale=1.05)
        boxes, scores = [], []
        for (x, y, rw, rh), wgt in zip(rects, np.ravel(weights) if len(rects) else []):
            if wgt < 0.5:
                continue
            boxes.append([int(x / scale), int(y / scale), int(rw / scale), int(rh / scale)])
            scores.append(float(wgt))
        if not boxes:
            return []
        keep = cv2.dnn.NMSBoxes(boxes, scores, 0.5, 0.4)
        out = []
        for i in np.array(keep).flatten():
            x, y, bw, bh = boxes[i]
            out.append(Detection(x, y, x + bw, y + bh, min(1.0, scores[i] / 2)))
        return out


class AsyncDetector:
    """Runs a detector on the newest frame in a background thread."""

    def __init__(self, detector):
        self.detector = detector
        self._frame = None
        self._lock = threading.Lock()
        self._result = []
        self._result_time = 0.0
        self._fps = 0.0
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def submit(self, frame):
        with self._lock:
            self._frame = frame

    def latest(self, max_age=0.8):
        """Detections, or [] if the newest result is too old to trust."""
        with self._lock:
            if time.monotonic() - self._result_time > max_age:
                return [], False
            return list(self._result), True

    @property
    def fps(self):
        return self._fps

    def _loop(self):
        while self._running:
            with self._lock:
                frame, self._frame = self._frame, None
            if frame is None:
                time.sleep(0.005)
                continue
            t0 = time.monotonic()
            try:
                dets = self.detector.detect(frame)
            except Exception as e:
                print(f"[pedestrian] detector error: {e}")
                dets = []
            t1 = time.monotonic()
            self._fps = 0.8 * self._fps + 0.2 * (1.0 / max(1e-3, t1 - t0))
            with self._lock:
                self._result = dets
                self._result_time = t1

    def stop(self):
        self._running = False
        self._thread.join(timeout=1.0)
