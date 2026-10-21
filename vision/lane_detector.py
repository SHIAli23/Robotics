"""
lane_detector.py - AEGIS-4 Vision
Finds the two white lane boundaries on the black floor and returns where the
lane centre is relative to the robot.

Why it copes with shadows and bad lighting
------------------------------------------
A plain "pixel brighter than X = white" rule fails as soon as a shadow falls
on the track (the line in the shadow is darker than X) or a lamp makes a
bright patch on the floor (the patch is brighter than X).

Instead we use a TOP-HAT filter: for every pixel it asks "is this pixel
brighter than its local surroundings?" A white line is a THIN bright stripe,
so it stands out against its own neighbourhood whether that neighbourhood is
in shadow or in light. Large bright patches (glare, reflections) are wider
than the filter and get removed. On top of that we require low colour
saturation (white/grey), so red/green objects are not mistaken for lines.

Then, on several horizontal scan rows, we pick the white segment closest to
where each line is expected (tracking from row to row and frame to frame),
fit a smooth curve to each side, and remember the lane width so that if one
line disappears (curve, gap, shadow) we can still estimate the centre.
"""

import cv2
import numpy as np


class LaneResult:
    def __init__(self):
        self.left_fit = None         # x = f(y) polynomial coefficients (full-image y)
        self.right_fit = None
        self.left_pts = []
        self.right_pts = []
        self.center_x = None         # lane centre at the look-ahead row
        self.look_y = None
        self.error = 0.0             # -1 (lane is far left) .. +1 (far right)
        self.heading = 0.0           # lane direction, + means curving right
        self.found = False
        self.both = False
        self.mask = None             # binary white-line mask (ROI only)
        self.roi_top = 0


class LaneDetector:
    def __init__(self, roi_top=0.45, n_rows=16, look_ahead=0.45,
                 min_contrast=12, max_saturation=70):
        """
        roi_top     : only look at the image below this fraction of its height
        n_rows      : number of scan rows inside the ROI
        look_ahead  : where (0 = bottom, 1 = top of ROI) the steering target is
        min_contrast: how much brighter than surroundings a line pixel must be
        max_saturation: colourfulness (max-min channel) above this is not "white"
        """
        self.roi_top = roi_top
        self.n_rows = n_rows
        self.look_ahead = look_ahead
        self.min_contrast = min_contrast
        self.max_saturation = max_saturation

        self.prev_left = None        # previous-frame fits for tracking
        self.prev_right = None
        self.lost_left = 99
        self.lost_right = 99
        self.width_model = None      # lane width (px) at each scan row
        self._kernel = None

    # ---------------------------------------------------------- white mask
    def white_mask(self, bgr):
        h, w = bgr.shape[:2]
        y0 = int(h * self.roi_top)
        roi = bgr[y0:]
        L = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        # colourfulness = brightest channel - dimmest channel (stable for
        # near-white pixels, unlike HLS saturation)
        S = cv2.subtract(roi.max(axis=2), roi.min(axis=2))

        # Work at half resolution (4x faster). Round kernel wider than the
        # widest line: thin lines survive, round glare spots are removed.
        rh, rw = L.shape
        Ls = cv2.resize(L, (rw // 2, rh // 2), interpolation=cv2.INTER_AREA)
        if self._kernel is None or self._kernel_w != w:
            k = max(15, (w // 18) | 1)
            self._kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
            self._kernel_w = w
        Ls = cv2.GaussianBlur(Ls, (3, 3), 0)
        background = cv2.morphologyEx(Ls, cv2.MORPH_OPEN, self._kernel)
        tophat = cv2.subtract(Ls, background)

        # A line pixel must be (a) clearly brighter than its local background
        # AND (b) several times brighter than it. (b) is what keeps lines
        # inside dark shadows: a shadowed line is dim, but still ~3x brighter
        # than the shadowed floor around it.
        ratio = (Ls.astype(np.float32) + 4) / (background.astype(np.float32) + 12)
        line = (tophat > self.min_contrast) & (ratio > 1.8)
        line = cv2.resize(line.astype(np.uint8), (rw, rh),
                          interpolation=cv2.INTER_NEAREST) > 0
        mask = (line & (S < self.max_saturation)).astype(np.uint8) * 255

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE,
                                cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5)))
        return mask, y0

    # --------------------------------------------------------- scan rows
    @staticmethod
    def _segments(row, max_w):
        """Return centres of white runs in a 1-D mask row."""
        r = (row > 0).astype(np.int8)
        d = np.diff(np.concatenate(([0], r, [0])))
        starts = np.where(d == 1)[0]
        ends = np.where(d == -1)[0]
        widths = ends - starts
        keep = (widths >= 2) & (widths <= max_w)
        return ((starts + ends) / 2.0)[keep]

    @staticmethod
    def _eval(fit, y):
        return float(np.polyval(fit, y))

    @staticmethod
    def _fit(pts):
        if len(pts) < 3:
            return None
        ys = np.array([p[1] for p in pts], float)
        xs = np.array([p[0] for p in pts], float)
        deg = 2 if len(pts) >= 6 else 1
        fit = np.polyfit(ys, xs, deg)
        res = np.abs(np.polyval(fit, ys) - xs)
        good = res < max(6.0, 2.5 * np.median(res) + 1e-6)
        if good.sum() >= 3 and good.sum() < len(pts):
            deg = 2 if good.sum() >= 6 else 1
            fit = np.polyfit(ys[good], xs[good], deg)
        if len(fit) == 2:                    # store everything as degree 2
            fit = np.array([0.0, fit[0], fit[1]])
        return fit

    def detect(self, bgr):
        h, w = bgr.shape[:2]
        res = LaneResult()
        mask, y0 = self.white_mask(bgr)
        res.mask, res.roi_top = mask, y0
        rh = mask.shape[0]

        rows = np.linspace(rh - 4, 4, self.n_rows).astype(int)     # bottom -> top
        if self.width_model is None or len(self.width_model) != len(rows):
            # first guess: lane spans ~60% of the width at the bottom, 35% at the top
            self.width_model = np.linspace(0.60 * w, 0.35 * w, len(rows))

        wide = 0.30 * w
        narrow = 0.10 * w
        left_pts, right_pts = [], []
        exp_l = exp_r = None

        for i, ry in enumerate(rows):
            y = ry + y0
            band = mask[max(0, ry - 2):ry + 3].max(axis=0)
            segs = self._segments(band, max_w=0.15 * w)
            if len(segs) == 0:
                continue

            # expected positions: from this frame's previous row, else last frame
            if exp_l is None:
                el = self._eval(self.prev_left, y) if (self.prev_left is not None and self.lost_left < 5) else None
            else:
                el = exp_l
            if exp_r is None:
                er = self._eval(self.prev_right, y) if (self.prev_right is not None and self.lost_right < 5) else None
            else:
                er = exp_r
            win_l = narrow if el is not None else wide
            win_r = narrow if er is not None else wide
            if el is None:
                el = w / 2 - self.width_model[i] / 2
            if er is None:
                er = w / 2 + self.width_model[i] / 2

            cl = segs[np.argmin(np.abs(segs - el))]
            cr = segs[np.argmin(np.abs(segs - er))]
            ok_l = abs(cl - el) < win_l
            ok_r = abs(cr - er) < win_r
            if ok_l and ok_r and abs(cr - cl) < 0.12 * w:
                # both "found" the same segment: give it to the closer one
                if abs(cl - el) < abs(cr - er):
                    ok_r = False
                else:
                    ok_l = False
            if ok_l:
                left_pts.append((cl, y)); exp_l = cl
            if ok_r:
                right_pts.append((cr, y)); exp_r = cr
            if ok_l and ok_r and cr > cl:
                self.width_model[i] = 0.9 * self.width_model[i] + 0.1 * (cr - cl)

        lf, rf = self._fit(left_pts), self._fit(right_pts)
        # sanity: left must be left of right at the bottom
        if lf is not None and rf is not None and self._eval(lf, h - 1) >= self._eval(rf, h - 1):
            if len(left_pts) >= len(right_pts):
                rf = None
            else:
                lf = None

        self.lost_left = 0 if lf is not None else self.lost_left + 1
        self.lost_right = 0 if rf is not None else self.lost_right + 1
        if lf is not None:
            self.prev_left = lf
        if rf is not None:
            self.prev_right = rf

        res.left_fit, res.right_fit = lf, rf
        res.left_pts, res.right_pts = left_pts, right_pts

        # ---- lane centre at the look-ahead row
        look_i = int(round(self.look_ahead * (len(rows) - 1)))
        look_y = int(rows[look_i] + y0)
        res.look_y = look_y
        half_w = self.width_model[look_i] / 2
        xl = self._eval(lf, look_y) if lf is not None else None
        xr = self._eval(rf, look_y) if rf is not None else None
        if xl is not None and xr is not None:
            cx = (xl + xr) / 2
            res.both = True
        elif xl is not None:
            cx = xl + half_w
        elif xr is not None:
            cx = xr - half_w
        else:
            cx = None

        if cx is not None:
            res.found = True
            res.center_x = cx
            res.error = float(np.clip((cx - w / 2) / (w / 2), -1, 1))
            # heading: how the centre moves between bottom and look-ahead row
            y_bot = h - 1
            bl = self._eval(lf, y_bot) if lf is not None else None
            br = self._eval(rf, y_bot) if rf is not None else None
            hb = self.width_model[0] / 2
            if bl is not None and br is not None:
                cb = (bl + br) / 2
            elif bl is not None:
                cb = bl + hb
            elif br is not None:
                cb = br - hb
            else:
                cb = cx
            res.heading = float(np.clip((cx - cb) / (w / 2), -1, 1))
        return res

    # ------------------------------------------------------------ drawing
    def draw(self, img, res, show_mask=True):
        h, w = img.shape[:2]
        if show_mask and res.mask is not None:
            overlay = img[res.roi_top:]
            overlay[res.mask > 0] = (0.4 * overlay[res.mask > 0] + (0, 153, 0)).astype(np.uint8)
        cv2.line(img, (0, res.roi_top), (w, res.roi_top), (90, 90, 90), 1)
        ys = np.linspace(res.roi_top, h - 1, 20)
        for fit, col in ((res.left_fit, (255, 120, 0)), (res.right_fit, (0, 120, 255))):
            if fit is not None:
                pts = np.array([(np.polyval(fit, y), y) for y in ys], np.int32)
                cv2.polylines(img, [pts], False, col, 3)
        for x, y in res.left_pts:
            cv2.circle(img, (int(x), int(y)), 3, (255, 200, 0), -1)
        for x, y in res.right_pts:
            cv2.circle(img, (int(x), int(y)), 3, (0, 200, 255), -1)
        cv2.line(img, (w // 2, h - 30), (w // 2, h), (255, 255, 255), 2)
        if res.found:
            cv2.circle(img, (int(res.center_x), res.look_y), 8, (0, 255, 255), -1)
            cv2.line(img, (w // 2, h - 1), (int(res.center_x), res.look_y), (0, 255, 255), 2)
        return img
