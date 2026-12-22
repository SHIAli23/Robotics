"""9_SIMULATION: closed-loop simulation of the robot on the traced competition track, using the REAL vision_drive.py code
(TrackFinder + Brain.decide_track + Brain.smooth)."""
import sys, time, math
import numpy as np, cv2
import os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import vision_drive as vd

P = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'track_centerline_mm.npy'))     # mat coords (x right, y down), mm
RES = 1.0                                                     # mm per texture pixel
MARGIN = 400


def make_texture(P, glare=True, seed=0):
    rng = np.random.default_rng(seed)
    xmin, ymin = P.min(0) - MARGIN
    xmax, ymax = P.max(0) + MARGIN
    Wt, Ht = int((xmax - xmin) / RES), int((ymax - ymin) / RES)
    tex = np.full((Ht, Wt, 3), (228, 230, 232), np.uint8)
    pts = ((P - [xmin, ymin]) / RES).astype(np.int32).reshape(-1, 1, 2)
    cv2.polylines(tex, [pts], False, (25, 25, 28), int(137 / RES), cv2.LINE_AA)
    for side in (-1, 1):                                          # white edge lines inside the road
        d = np.gradient(P, axis=0); n = np.c_[-d[:, 1], d[:, 0]]; n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
        e = ((P + side * 52 * n - [xmin, ymin]) / RES).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(tex, [e], False, (235, 235, 235), int(8 / RES), cv2.LINE_AA)
    cv2.polylines(tex, [pts], False, (175, 120, 70), int(21 / RES), cv2.LINE_AA)   # blue centre line (BGR)
    # FINISH: road just ends (the polyline ends) - START stub too
    cv2.circle(tex, tuple(((np.array([355, 165]) * 137 / 32.6 - [xmin, ymin]) / RES).astype(int)), 45, (40, 40, 210), -1)  # red dot on the mat
    if glare:                                                    # glossy mat: bright glare blobs + creases
        for _ in range(60):
            c = (int(rng.uniform(0, Wt)), int(rng.uniform(0, Ht)))
            ov = tex.copy(); cv2.ellipse(ov, c, (int(rng.uniform(30, 150)), int(rng.uniform(10, 60))), rng.uniform(0, 180), 0, 360, (255, 255, 255), -1)
            tex = cv2.addWeighted(ov, 0.25, tex, 0.75, 0)
        for _ in range(40):
            a = (int(rng.uniform(0, Wt)), int(rng.uniform(0, Ht))); b = (a[0] + int(rng.uniform(-400, 400)), a[1] + int(rng.uniform(-400, 400)))
            cv2.line(tex, a, b, (200, 200, 205), 2, cv2.LINE_AA)
    return tex, xmin, ymin


class Cam:
    def __init__(self, tilt=30, hfov=60, height=150, ahead=80, W=640, H=360, maxd=1400):
        f = (W / 2) / math.tan(math.radians(hfov / 2))
        u, v = np.meshgrid(np.arange(W), np.arange(H))
        xc, yc = (u - W / 2) / f, (v - H / 2) / f
        th = math.radians(tilt)
        Z = np.array([math.cos(th), 0, -math.sin(th)]); Y = np.array([-math.sin(th), 0, -math.cos(th)]); X = np.array([0, -1, 0])
        d = xc[..., None] * X + yc[..., None] * Y + Z
        t = np.where(d[..., 2] < -1e-6, -height / np.minimum(d[..., 2], -1e-6), np.inf)
        self.F = ahead + t * d[..., 0]; self.L = t * d[..., 1]
        self.valid = np.isfinite(t) & (self.F < maxd)
        self.F = np.where(self.valid, self.F, 0).astype(np.float32); self.L = np.where(self.valid, self.L, 0).astype(np.float32)
        self.W, self.H = W, H

    def render(self, tex, xmin, ymin, x, y, yaw, light=1.0, noise=4, rng=None):
        c, s = math.cos(yaw), math.sin(yaw)
        X = x + self.F * c - self.L * s
        Yw = y + self.F * s + self.L * c                         # world y-up
        mapx = ((X - xmin) / RES).astype(np.float32)
        mapy = ((-Yw - ymin) / RES).astype(np.float32)
        img = cv2.remap(tex, mapx, mapy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(120, 115, 110))
        img[~self.valid] = (150, 140, 130)
        img = cv2.GaussianBlur(img, (5, 5), 0)
        if light != 1.0:
            img = cv2.convertScaleAbs(img, alpha=light)
        if noise and rng is not None:
            img = cv2.add(img, rng.integers(0, noise, img.shape, dtype=np.uint8))
        return img


def run(tilt=30, hfov=60, height=150, gain=3.0, db=45, track=206, fps=10, lag=0.12, latency=1, cfg_over=None,
        seed=0, light=1.0, noise=6, maxt=150, scale=1.0, start_off=(0, 0, 0), verbose=False, save=None, gyro=True):
    rng = np.random.default_rng(seed)
    Ps = P * scale
    tex, xmin, ymin = make_texture(Ps, seed=seed)
    cam = Cam(tilt, hfov, height)
    cfg = vd.load_config.__wrapped__() if hasattr(vd.load_config, '__wrapped__') else dict(vd.DEFAULTS)
    cfg = dict(vd.DEFAULTS); cfg['hue'] = {k: [list(r) for r in v] for k, v in vd.DEFAULTS['hue'].items()}
    if cfg_over: cfg.update(cfg_over)
    tf, brain = vd.TrackFinder(cfg), vd.Brain(cfg, 'track')
    # world (y-up): start at the START end, heading along the road
    W0 = np.c_[Ps[:, 0], -Ps[:, 1]]
    d0 = W0[3] - W0[0]; yaw = math.atan2(d0[1], d0[0]) + math.radians(start_off[2])
    nrm = np.array([-math.sin(yaw), math.cos(yaw)])
    x, y = W0[1] + start_off[0] * nrm
    yaw0 = yaw
    vl = vr = 0.0
    dt = 1.0 / fps
    t = 0.0; hist = []; frames = []
    brain.lane_seen = brain.prev_t = 0.0
    pend = []
    cum = np.r_[0, np.cumsum(np.linalg.norm(np.diff(W0, axis=0), axis=1))]
    maxerr, idx, stopped_at_end, stop_t = 0.0, 0, False, None
    while t < maxt:
        img = cam.render(tex, xmin, ymin, x, y, yaw, light, noise, rng)
        pend.append(img)
        img = pend.pop(0) if len(pend) > latency else pend[0]
        lane = tf.detect(img)
        imu = {"heading": math.degrees(yaw - yaw0), "rate": 0.0, "tilt": 0} if gyro else None   # MPU-6050
        l, r, why = brain.decide(img.shape, [], None, lane, t, imu)
        l, r = brain.smooth(l, r, dt)
        # motors
        def ws(p):
            return 0.0 if abs(p) < db else gain * (abs(p) - db) * np.sign(p)
        a = 1 - math.exp(-dt / lag)
        vl += a * (ws(l) - vl); vr += a * (ws(r) - vr)
        v, w = (vl + vr) / 2, (vr - vl) / track
        yaw += w * dt; x += v * math.cos(yaw) * dt; y += v * math.sin(yaw) * dt
        t += dt
        # error vs centreline (search near last index to avoid jumping to a neighbouring road)
        lo, hi = max(0, idx - 40), min(len(W0), idx + 80)
        dd = np.linalg.norm(W0[lo:hi] - [x, y], axis=1); j = int(np.argmin(dd)); idx = lo + j; err = dd[j]
        maxerr = max(maxerr, err)
        hist.append((t, x, y, err, idx, l, r, why))
        if save is not None and len(frames) < 4000:
            frames.append(img)
        if err > 150:
            return dict(ok=False, reason=f"off road at {cum[idx] / 1000:.2f} m ({why})", t=t, maxerr=maxerr, prog=cum[idx] / cum[-1], hist=hist, frames=frames)
        if l == 0 and r == 0 and v < 5 and "end of road" in why:
            return dict(ok=cum[idx] / cum[-1] > 0.95, reason=f"stopped: {why} at {cum[idx] / cum[-1] * 100:.0f} %", t=t, maxerr=maxerr, prog=cum[idx] / cum[-1], hist=hist, frames=frames)
    return dict(ok=False, reason="timeout", t=t, maxerr=maxerr, prog=cum[idx] / cum[-1], hist=hist)


if __name__ == '__main__':
    r = run(verbose=True)
    print(r['ok'], r['reason'], f"t={r['t']:.1f}s maxerr={r['maxerr']:.0f}mm prog={r['prog']*100:.0f}%")
