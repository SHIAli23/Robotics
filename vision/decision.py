"""
decision.py - AEGIS-4 Vision
Turns what the camera sees into a driving decision.

States (highest priority first):
  STOP - PEDESTRIAN    person in/near our lane and close -> stop, wait until clear
  STOP - RED LIGHT     red lamp confirmed -> stop until green (or red gone 3 s)
  STOP - LANE LOST     no lane for longer than the gap allowance
  SLOW - PEDESTRIAN    person visible ahead but not yet close / not in lane
  GAP - HOLD COURSE    lane briefly missing (lane discontinuity): keep last steering, slow
  DRIVE                follow the lane centre

Output: left / right wheel commands from -1.0 to +1.0.
"""

import time

import numpy as np


class Decision:
    def __init__(self, base_speed=0.55, slow_speed=0.30, kp=0.9, kd=0.35,
                 k_heading=0.5, gap_time=0.7, clear_time=1.2,
                 red_timeout=3.0):
        self.base_speed = base_speed
        self.slow_speed = slow_speed
        self.kp, self.kd, self.k_heading = kp, kd, k_heading
        self.gap_time = gap_time        # how long to drive "blind" over a gap
        self.clear_time = clear_time    # person must be gone this long to resume
        self.red_timeout = red_timeout

        self.state = "DRIVE"
        self.steer = 0.0
        self._prev_err = None
        self._prev_t = time.monotonic()
        self._lane_seen_t = time.monotonic()
        self._danger_hits = 0
        self._last_danger_t = 0.0
        self._ped_stop = False
        self._red_stop = False
        self._red_seen_t = 0.0
        self.reason = ""

    # ------------------------------------------------------------------
    @staticmethod
    def corridor_at(lane, y, w):
        """x-range of our lane at image row y (wider safety margin)."""
        xs = []
        for fit in (lane.left_fit, lane.right_fit):
            if fit is not None:
                xs.append(float(np.polyval(fit, y)))
        if len(xs) == 2:
            lo, hi = min(xs), max(xs)
        else:
            lo, hi = 0.2 * w, 0.8 * w
        margin = 0.10 * w
        return lo - margin, hi + margin

    def classify_people(self, people, lane, w, h):
        """Return (danger_close, danger_far) and tag each detection."""
        close = far = False
        for p in people:
            cy = min(p.y2, h - 1)                      # feet position
            lo, hi = self.corridor_at(lane, cy, w)
            overlap = min(p.x2, hi) - max(p.x1, lo)
            in_path = overlap > 0.25 * (p.x2 - p.x1)
            near = p.y2 > 0.55 * h or p.height > 0.35 * h
            p.in_path, p.near = in_path, near
            if in_path and near:
                close = True
            elif in_path or near:
                far = True
        return close, far

    # ------------------------------------------------------------------
    def update(self, lane, people, people_valid, light, w, h):
        now = time.monotonic()
        dt = max(1e-3, now - self._prev_t)
        self._prev_t = now

        # ---- pedestrian (with debounce: 2 hits to stop, clear_time to resume)
        close, far = self.classify_people(people, lane, w, h) if people_valid else (False, False)
        if close:
            self._danger_hits += 1
            self._last_danger_t = now
        else:
            self._danger_hits = 0
        if self._danger_hits >= 2:
            self._ped_stop = True
        if self._ped_stop and not close and now - self._last_danger_t > self.clear_time:
            self._ped_stop = False

        # ---- traffic light
        if light == "RED":
            self._red_stop = True
            self._red_seen_t = now
        elif light == "GREEN":
            self._red_stop = False
        elif self._red_stop and now - self._red_seen_t > self.red_timeout:
            self._red_stop = False

        # ---- steering (PD on lane centre + heading feed-forward)
        if lane.found:
            self._lane_seen_t = now
            err = lane.error + self.k_heading * lane.heading
            if self._prev_err is None or dt > 0.5:
                d = 0.0                       # first frame: no derivative kick
            else:
                d = float(np.clip((err - self._prev_err) / dt, -5, 5))
            self._prev_err = err
            self.steer = float(np.clip(self.kp * err + self.kd * d * 0.05, -1, 1))
        lane_missing_for = now - self._lane_seen_t

        # ---- choose state
        if self._ped_stop:
            self.state, speed = "STOP - PEDESTRIAN", 0.0
        elif self._red_stop:
            self.state, speed = "STOP - RED LIGHT", 0.0
        elif lane_missing_for > self.gap_time:
            self.state, speed = "STOP - LANE LOST", 0.0
        elif not lane.found:
            self.state, speed = "GAP - HOLD COURSE", self.slow_speed
        elif far or (people_valid and self._danger_hits > 0):
            self.state, speed = "SLOW - PEDESTRIAN", self.slow_speed
        else:
            # slow down automatically in sharp curves
            speed = self.base_speed * (1.0 - 0.45 * min(1.0, abs(self.steer)))
            self.state = "DRIVE"

        if speed == 0.0:
            return self.state, 0.0, 0.0
        turn = self.steer * 0.8
        left = float(np.clip(speed + turn * speed, -1, 1))
        right = float(np.clip(speed - turn * speed, -1, 1))
        return self.state, left, right
