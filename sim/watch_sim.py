"""watch_sim.py - watch the robot drive the competition track IN SIMULATION (no robot needed).
Uses the real vision_drive.py steering. Left: what the robot's camera sees. Right: the track from above.
  py -3.12 sim/watch_sim.py [--tilt 32] [--save sim.mp4]      Q = quit
"""
import argparse, math, os, sys
import numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim
import vision_drive as vd

ap = argparse.ArgumentParser()
ap.add_argument("--tilt", type=float, default=31)
ap.add_argument("--height", type=float, default=100)
ap.add_argument("--speed", type=int, default=None)
ap.add_argument("--save", default=None)
ap.add_argument("--no-window", action="store_true")
a = ap.parse_args()

frames = []
over = {"cam_tilt_deg": 30, "cam_height_mm": a.height}
if a.speed:
    over["base_speed"] = a.speed
log = []
orig = vd.Brain.decide_track
def spy(self, speed, why, lane, now):
    out = orig(self, speed, why, lane, now); log.append((lane, out)); return out
vd.Brain.decide_track = spy
r = sim.run(tilt=a.tilt, height=a.height, cfg_over=over, save=True)
print(r["reason"], f"time {r['t']:.0f} s, max distance from the centre line {r['maxerr']:.0f} mm")
tex, xmin, ymin = sim.make_texture(sim.P)
top = cv2.resize(tex, None, fx=0.25, fy=0.25)
trail = top.copy()
out = None
for i, (f, h) in enumerate(zip(r["frames"], r["hist"])):
    f = f.copy()
    lane, res = log[i] if i < len(log) else (None, (0, 0, ""))
    if lane and lane.get("chain"):
        cv2.polylines(f, [np.array(lane["chain"], np.int32)], False, (0, 255, 255), 3)
    cv2.rectangle(f, (0, 0), (640, 30), (0, 0, 0), -1)
    cv2.putText(f, f"{h[7][:44]}   L {h[5]} R {h[6]}", (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
    x, y = int((h[1] - xmin) * 0.25), int((-h[2] - ymin) * 0.25)
    cv2.circle(trail, (x, y), 3, (0, 0, 255), -1)
    t2 = trail.copy(); cv2.circle(t2, (x, y), 9, (0, 200, 0), 2)
    t2 = cv2.resize(t2, (int(t2.shape[1] * 360 / t2.shape[0]), 360))
    frame = np.hstack([f, t2])
    if a.save:
        if out is None:
            out = cv2.VideoWriter(a.save, cv2.VideoWriter_fourcc(*"mp4v"), 20, (frame.shape[1], frame.shape[0]))
        out.write(frame)
    if not a.no_window:
        cv2.imshow("simulation (Q = quit)", frame)
        if (cv2.waitKey(50) & 0xFF) == ord("q"):
            break
if out is not None:
    out.release()
cv2.destroyAllWindows()
