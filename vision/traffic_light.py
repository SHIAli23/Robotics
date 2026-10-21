"""
traffic_light.py - AEGIS-4 Vision
Finds the small (about 3 x 3 cm) RGB traffic-light lamp and reports RED / GREEN.

How: in the upper part of the RAW image (true colours), look for small,
compact, bright, strongly coloured blobs. A lamp must be seen in several
frames in a row before it counts, so a single red pixel cluster on a T-shirt
or a reflection does not stop the robot.

TUNE ON THE REAL LAMP: if the real lamp is missed or something else is
mistaken for it, adjust the HSV ranges and size limits below.
"""

import cv2
import numpy as np


class TrafficLightDetector:
    # HSV ranges (OpenCV hue is 0..179)
    RED_RANGES = [((0, 110, 140), (9, 255, 255)), ((170, 110, 140), (179, 255, 255))]
    GREEN_RANGES = [((42, 90, 120), (92, 255, 255))]

    def __init__(self, search_bottom=0.70, min_area_frac=0.00004,
                 max_area_frac=0.006, confirm_frames=3):
        self.search_bottom = search_bottom   # only search the top 70 % of the image
        self.min_area_frac = min_area_frac
        self.max_area_frac = max_area_frac
        self.confirm_frames = confirm_frames
        self._count = {"RED": 0, "GREEN": 0}
        self.state = "NONE"
        self.box = None

    def _blobs(self, hsv, ranges, area_min, area_max):
        mask = None
        for lo, hi in ranges:
            m = cv2.inRange(hsv, np.array(lo), np.array(hi))
            mask = m if mask is None else (mask | m)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
        mask = cv2.dilate(mask, np.ones((3, 3), np.uint8))
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        best = None
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if not (area_min <= area <= area_max):
                continue
            aspect = w / float(h)
            fill = area / float(w * h)
            if not (0.5 <= aspect <= 2.0) or fill < 0.45:   # compact, lamp-like
                continue
            v = hsv[y:y + h, x:x + w, 2].mean()
            score = area * (v / 255.0)
            if best is None or score > best[0]:
                best = (score, (x, y, w, h))
        return best

    def detect(self, raw_bgr):
        h, w = raw_bgr.shape[:2]
        top = raw_bgr[: int(h * self.search_bottom)]
        hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
        a_min = self.min_area_frac * w * h
        a_max = self.max_area_frac * w * h
        red = self._blobs(hsv, self.RED_RANGES, a_min, a_max)
        green = self._blobs(hsv, self.GREEN_RANGES, a_min, a_max)

        seen = None
        if red and (not green or red[0] >= green[0]):
            seen, box = "RED", red[1]
        elif green:
            seen, box = "GREEN", green[1]

        for c in ("RED", "GREEN"):
            self._count[c] = self._count[c] + 1 if seen == c else max(0, self._count[c] - 1)
        if seen and self._count[seen] >= self.confirm_frames:
            self.state, self.box = seen, box
        elif self._count["RED"] == 0 and self._count["GREEN"] == 0:
            self.state, self.box = "NONE", None
        return self.state

    def draw(self, img):
        if self.box is not None and self.state != "NONE":
            x, y, w, h = self.box
            col = (0, 0, 255) if self.state == "RED" else (0, 255, 0)
            cv2.rectangle(img, (x - 4, y - 4), (x + w + 4, y + h + 4), col, 2)
            cv2.putText(img, f"LIGHT {self.state}", (x - 30, y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
        return img
