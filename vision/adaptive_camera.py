"""
adaptive_camera.py - AEGIS-4 Vision
USB web camera driver with automatic lighting adaptation.

Runs fully offline on the Raspberry Pi 5 (Python 3 + OpenCV only).
Import it from the lane / traffic-light code later:

    from adaptive_camera import AdaptiveCamera
    cam = AdaptiveCamera(source=0, width=640, height=480, fps=30)
    cam.start()
    raw, enhanced, info = cam.read()
    ...
    cam.stop()

Lighting adaptation happens in two layers:

1. HARDWARE (on the camera itself)
   Webcam auto-exposure averages the whole picture. Our arena is mostly BLACK
   with thin WHITE lines, so ordinary auto-exposure brightens the black floor
   and "burns out" the white lines and the small traffic-light lamp.
   If the webcam allows manual exposure, this module runs its own exposure
   loop that keeps the BRIGHTEST details (98th percentile) just below
   clipping, and caps the exposure time so the image doesn't blur when the
   robot moves. If the webcam refuses manual exposure, the module falls back
   to the camera's own auto-exposure and relies on layer 2.

2. SOFTWARE (on every frame)
   - white balance (gray-world, clamped and smoothed so red/green lamps keep
     their colour)
   - robust contrast stretch (percentile based, smoothed between frames)
   - CLAHE local contrast on the brightness channel (lifts shadows on the
     track without blowing out bright areas)
   - mild noise reduction when the scene is dark

Every frame also gets a quality report: brightness, contrast, glare,
sharpness (blur) and an overall status: OK / DARK / GLARE / LOW CONTRAST / BLURRY.
"""

import os
import sys
import threading
import time

# hide OpenCV's noisy backend warnings when probing cameras
os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")
os.environ.setdefault("OPENCV_VIDEOIO_PRIORITY_OBSENSOR", "0")

import cv2
import numpy as np

try:
    cv2.utils.logging.setLogLevel(cv2.utils.logging.LOG_LEVEL_SILENT)
except Exception:
    pass


def camera_backends():
    """Native webcam system for each OS, tried in order."""
    if sys.platform.startswith("win"):
        return [cv2.CAP_DSHOW, cv2.CAP_MSMF]
    if sys.platform == "darwin":
        return [cv2.CAP_AVFOUNDATION]
    return [cv2.CAP_V4L2, cv2.CAP_ANY]       # Linux / Raspberry Pi


def open_camera(index):
    """Open a webcam by number with the right backend; None if it fails."""
    for backend in camera_backends():
        cap = cv2.VideoCapture(index, backend)
        if cap.isOpened():
            ok, _ = cap.read()
            if ok:
                return cap
        cap.release()
    return None


def list_cameras(max_index=6):
    """Return the camera numbers that deliver an image."""
    found = []
    for i in range(max_index):
        cap = open_camera(i)
        if cap is not None:
            w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            found.append((i, w, h))
            cap.release()
    return found


class AdaptiveCamera:
    # ---- tuning constants (change these during testing if needed) ----
    TARGET_HIGHLIGHT = 225      # wanted 98th-percentile brightness of RAW frame
    HIGHLIGHT_DEADBAND = 18     # don't touch exposure inside +/- this band
    EXPOSURE_STEP_LIMIT = 1.35  # max exposure change factor per adjustment
    ADJUST_EVERY_N_FRAMES = 3   # give the sensor time to apply each change

    CLAHE_CLIP = 2.0
    CLAHE_TILES = (8, 8)
    WB_GAIN_LIMITS = (0.85, 1.2)
    SMOOTHING = 0.15            # 0..1, how fast software corrections follow

    # quality thresholds (raw frame, 0..255 grey levels)
    DARK_P98 = 90               # brightest details below this -> too dark
    GLARE_FRACTION = 0.03       # >3 % of pixels clipped -> glare
    LOW_CONTRAST = 60           # p98 - p2 below this -> washed-out image
    BLUR_SHARPNESS = 60.0       # Laplacian variance below this -> blurry

    def __init__(self, source=0, width=640, height=480, fps=30,
                 hardware_exposure=True, max_exposure_ms=None,
                 enhance=True, white_balance=True):
        self.source = source
        self.req_width, self.req_height, self.req_fps = width, height, fps
        self.want_hw_exposure = hardware_exposure
        # cap exposure at ~half a frame period to limit motion blur
        self.max_exposure_ms = max_exposure_ms or (1000.0 / fps) * 0.5
        self.enhance = enhance
        self.white_balance = white_balance

        self.cap = None
        self.hw_exposure_ok = False
        self.exposure = None
        self.exp_min, self.exp_max = 1.0, 5000.0

        self._lock = threading.Lock()
        self._frame = None
        self._frame_id = 0
        self._last_read_id = -1
        self._running = False
        self._thread = None
        self._is_file = isinstance(source, str) and not source.isdigit()

        self._frame_times = []
        self._wb_gains = np.ones(3, np.float32)
        self._lo, self._hi = 0.0, 255.0
        self._clahe = cv2.createCLAHE(clipLimit=self.CLAHE_CLIP,
                                      tileGridSize=self.CLAHE_TILES)
        self._n = 0

    # ------------------------------------------------------------------ setup
    def start(self):
        src = int(self.source) if str(self.source).isdigit() else self.source
        if isinstance(src, int):
            self.cap = open_camera(src)
        else:
            self.cap = cv2.VideoCapture(src)
        if self.cap is None or not self.cap.isOpened():
            raise RuntimeError(
                f"Could not open camera '{self.source}'. Check the USB cable and "
                "run  python camera_test.py --list  to see which numbers work.")

        if not self._is_file:
            # MJPG lets most USB webcams deliver 640x480@30 or more over USB
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.req_width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.req_height)
            self.cap.set(cv2.CAP_PROP_FPS, self.req_fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # always newest frame
            self._setup_hardware_exposure()

        ok, frame = self.cap.read()
        if not ok or frame is None:
            raise RuntimeError("Camera opened but returned no image.")
        self._frame = frame
        self._frame_id = 1

        self._running = True
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        return self

    def _setup_hardware_exposure(self):
        """Try to switch the webcam to manual exposure. Verify by reading back."""
        if not self.want_hw_exposure:
            self._set_auto_exposure()
            return
        # OpenCV/V4L2 uses 1 = manual, 3 = auto (older builds: 0.25 / 0.75)
        for manual_value in (1, 0.25):
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, manual_value)
            current = self.cap.get(cv2.CAP_PROP_EXPOSURE)
            if current is None or current <= 0:
                # Windows/DirectShow uses negative log2 units - not handled by
                # our loop, so leave the webcam on its own auto-exposure
                continue
            test = current * 1.5 + 5
            self.cap.set(cv2.CAP_PROP_EXPOSURE, test)
            time.sleep(0.15)
            readback = self.cap.get(cv2.CAP_PROP_EXPOSURE)
            if abs(readback - test) < max(2.0, 0.1 * test):
                self.hw_exposure_ok = True
                self.exposure = current
                self.cap.set(cv2.CAP_PROP_EXPOSURE, current)
                # V4L2 "exposure_time_absolute" is in 100 us units
                self.exp_max = max(5.0, self.max_exposure_ms * 10.0)
                self.exp_min = 1.0
                # auto white balance can stay on - our software WB is mild
                return
        # manual exposure not supported -> keep the camera's own auto exposure
        self._set_auto_exposure()

    def _set_auto_exposure(self):
        self.hw_exposure_ok = False
        for auto_value in (3, 0.75):
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, auto_value)

    def _reader(self):
        """Background thread: grab frames continuously so we never process old ones."""
        delay = 1.0 / self.req_fps if self._is_file else 0.0
        while self._running:
            ok, frame = self.cap.read()
            if not ok or frame is None:
                if self._is_file:      # loop video files for testing
                    self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                time.sleep(0.01)
                continue
            now = time.monotonic()
            with self._lock:
                self._frame = frame
                self._frame_id += 1
                self._frame_times.append(now)
                if len(self._frame_times) > 60:
                    self._frame_times.pop(0)
            if delay:
                time.sleep(delay)

    # --------------------------------------------------------------- reading
    def read(self, timeout=1.0):
        """Return (raw_frame, enhanced_frame, info_dict). Waits for a NEW frame."""
        t0 = time.monotonic()
        while True:
            with self._lock:
                if self._frame_id != self._last_read_id:
                    raw = self._frame.copy()
                    self._last_read_id = self._frame_id
                    break
            if time.monotonic() - t0 > timeout:
                raise RuntimeError("Camera stopped sending frames.")
            time.sleep(0.002)

        self._n += 1
        stats = self.measure(raw)
        if self.hw_exposure_ok and self._n % self.ADJUST_EVERY_N_FRAMES == 0:
            self._adjust_exposure(stats)

        enhanced = self.enhance_frame(raw, stats) if self.enhance else raw
        info = dict(stats)
        info.update(
            fps=self.camera_fps(),
            width=raw.shape[1], height=raw.shape[0],
            exposure=self.exposure if self.hw_exposure_ok else "auto",
            exposure_mode="adaptive (ours)" if self.hw_exposure_ok
                          else "camera auto",
        )
        return raw, enhanced, info

    def camera_fps(self):
        with self._lock:
            t = list(self._frame_times)
        if len(t) < 2:
            return 0.0
        return (len(t) - 1) / max(1e-6, t[-1] - t[0])

    # ------------------------------------------------------------ analysis
    def measure(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        small = cv2.resize(gray, (160, 120), interpolation=cv2.INTER_AREA)
        p2, p50, p98 = np.percentile(small, (2, 50, 98))
        clipped = float(np.mean(small >= 250))
        sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())

        problems = []
        if p98 < self.DARK_P98:
            problems.append("DARK")
        if clipped > self.GLARE_FRACTION:
            problems.append("GLARE")
        if (p98 - p2) < self.LOW_CONTRAST:
            problems.append("LOW CONTRAST")
        if sharp < self.BLUR_SHARPNESS and p98 >= self.DARK_P98:
            problems.append("BLURRY")
        return dict(mean=float(gray.mean()), p2=float(p2), median=float(p50),
                    p98=float(p98), clipped=clipped, sharpness=sharp,
                    status="OK" if not problems else " + ".join(problems))

    def _adjust_exposure(self, stats):
        """Keep the brightest details (white lines, lamps) just below clipping."""
        p98 = max(stats["p98"], 1.0)
        if abs(p98 - self.TARGET_HIGHLIGHT) < self.HIGHLIGHT_DEADBAND \
                and stats["clipped"] < self.GLARE_FRACTION:
            return
        if stats["clipped"] > self.GLARE_FRACTION:
            factor = 0.75                                 # glare: cut fast
        else:
            factor = self.TARGET_HIGHLIGHT / p98
        lim = self.EXPOSURE_STEP_LIMIT
        factor = float(np.clip(factor, 1 / lim, lim))
        new = float(np.clip(self.exposure * factor, self.exp_min, self.exp_max))
        if abs(new - self.exposure) >= 1.0:
            self.exposure = new
            self.cap.set(cv2.CAP_PROP_EXPOSURE, new)

    # --------------------------------------------------------- enhancement
    def enhance_frame(self, bgr, stats=None):
        img = bgr
        a = self.SMOOTHING

        # 1) white balance: gray-world on mid-tone pixels only
        if self.white_balance:
            small = cv2.resize(img, (160, 120), interpolation=cv2.INTER_AREA)
            s = small.reshape(-1, 3).astype(np.float32)
            lum = s.mean(axis=1)
            mask = (lum > 30) & (lum < 230)
            if mask.sum() > 200:
                means = s[mask].mean(axis=0) + 1e-3
                target = np.clip(means.mean() / means, *self.WB_GAIN_LIMITS)
                self._wb_gains = (1 - a) * self._wb_gains + a * target
            lut = np.clip(np.arange(256, dtype=np.float32)[:, None]
                          * self._wb_gains[None, :], 0, 255).astype(np.uint8)
            b, g, r = cv2.split(img)
            img = cv2.merge((cv2.LUT(b, lut[:, 0]), cv2.LUT(g, lut[:, 1]),
                             cv2.LUT(r, lut[:, 2])))

        # 2) work on brightness only (LAB) so colours stay correct
        lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
        L, A, B = cv2.split(lab)

        # 3) robust contrast stretch, smoothed so the image doesn't flicker
        small_L = cv2.resize(L, (160, 120), interpolation=cv2.INTER_AREA)
        lo, hi = np.percentile(small_L, (1, 99.5))
        hi = max(hi, lo + 50)           # don't amplify pure noise
        if self._n <= 1:                # first frame: start from real values
            self._lo, self._hi = lo, hi
        self._lo = (1 - a) * self._lo + a * lo
        self._hi = (1 - a) * self._hi + a * hi
        scale = 245.0 / max(1.0, self._hi - self._lo)
        lut = np.clip((np.arange(256) - self._lo) * scale, 0, 255).astype(np.uint8)
        L = cv2.LUT(L, lut)

        # 4) dark scene: remove sensor noise before boosting local contrast
        if stats is not None and "DARK" in stats["status"]:
            L = cv2.GaussianBlur(L, (3, 3), 0)

        # 5) CLAHE: brings out lines in shadows, tames bright patches
        L = self._clahe.apply(L)

        return cv2.cvtColor(cv2.merge((L, A, B)), cv2.COLOR_LAB2BGR)

    # ------------------------------------------------------------- cleanup
    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.cap:
            if not self._is_file:
                self._set_auto_exposure()   # leave webcam in a normal state
            self.cap.release()

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()
