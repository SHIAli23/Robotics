#!/usr/bin/env python3
"""
robot_vision.py - AEGIS-4 Vision main camera program

  camera (auto lighting) -> lane lines -> pedestrian -> traffic light
        -> decision (DRIVE / SLOW / STOP) -> wheel commands -> Arduino

Runs fully offline on a laptop now and on the Raspberry Pi 5 later.

Examples
  python robot_vision.py --camera 0                 # watch only, no motors
  python robot_vision.py --camera 0 --serial COM5   # also drive (Windows)
  python3 robot_vision.py --serial /dev/ttyACM0     # Raspberry Pi
  python robot_vision.py --list                     # which cameras work

Keys
  SPACE  pause / un-pause motors (the program STARTS PAUSED for safety)
  m      show / hide the white-line mask
  s      save a snapshot
  q/Esc  quit (motors are stopped)
"""

import argparse
import os
import time
from datetime import datetime

import cv2
import numpy as np

from adaptive_camera import AdaptiveCamera, list_cameras
from decision import Decision
from lane_detector import LaneDetector
from pedestrian_detector import AsyncDetector, PedestrianDetector
from traffic_light import TrafficLightDetector


class MotorLink:
    """Sends 'M,<left>,<right>' (-255..255) to the Arduino robot_drive sketch."""

    def __init__(self, port, baud=115200):
        import serial                      # pip install pyserial
        self.ser = serial.Serial(port, baud, timeout=0)
        time.sleep(2.0)                    # Arduino resets when the port opens
        self._last = 0.0

    def send(self, left, right, force=False):
        now = time.monotonic()
        if not force and now - self._last < 0.04:     # max 25 messages / s
            return
        self._last = now
        l, r = int(round(left * 255)), int(round(right * 255))
        self.ser.write(f"M,{l},{r}\n".encode())

    def close(self):
        try:
            for _ in range(3):
                self.send(0, 0, force=True)
                time.sleep(0.02)
            self.ser.close()
        except Exception:
            pass


def put(img, text, org, scale=0.55, col=(255, 255, 255), thick=1):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, col, thick)


def draw_people(img, people):
    for p in people:
        danger = getattr(p, "in_path", False) and getattr(p, "near", False)
        warn = getattr(p, "in_path", False) or getattr(p, "near", False)
        col = (0, 0, 255) if danger else ((0, 165, 255) if warn else (200, 200, 0))
        cv2.rectangle(img, (p.x1, p.y1), (p.x2, p.y2), col, 2)
        put(img, f"PERSON {p.conf:.2f}", (p.x1, max(15, p.y1 - 6)), 0.5, col)


def draw_hud(img, state, left, right, paused, info, ped_engine, ped_fps, fps, lane):
    h, w = img.shape[:2]
    if state.startswith("STOP"):
        col = (0, 0, 255)
    elif state.startswith("SLOW") or state.startswith("GAP"):
        col = (0, 165, 255)
    else:
        col = (0, 200, 0)
    cv2.rectangle(img, (0, 0), (w, 34), (0, 0, 0), -1)
    put(img, state, (8, 25), 0.8, col, 2)
    if paused:
        put(img, "MOTORS PAUSED (SPACE)", (w - 250, 25), 0.55, (0, 255, 255), 1)
    put(img, f"{fps:.0f} fps | light: {info['status']} | people: {ped_engine} {ped_fps:.0f} fps",
        (8, 54), 0.45)
    lane_txt = "both lines" if lane.both else ("one line" if lane.found else "NO LANE")
    put(img, f"lane: {lane_txt}  error {lane.error:+.2f}", (8, 74), 0.45)
    # wheel bars
    for i, (name, v) in enumerate((("L", left), ("R", right))):
        x = w - 60 + i * 28
        cv2.rectangle(img, (x, h - 110), (x + 18, h - 10), (80, 80, 80), 1)
        mid = h - 60
        top = int(mid - v * 50)
        cv2.rectangle(img, (x + 1, min(mid, top)), (x + 17, max(mid, top)), (0, 255, 255), -1)
        put(img, name, (x + 3, h - 115), 0.45)


def main():
    ap = argparse.ArgumentParser(description="AEGIS-4 vision: lanes, pedestrians, traffic light")
    ap.add_argument("--camera", default="0", help="camera number or video file")
    ap.add_argument("--list", action="store_true", help="list working cameras")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--serial", default=None, help="Arduino port, e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("--detector", default="auto", choices=["auto", "yolo", "hog", "off"])
    ap.add_argument("--model", default=None, help="custom YOLO .pt model")
    ap.add_argument("--no-lights", action="store_true", help="disable traffic-light detection")
    ap.add_argument("--speed", type=float, default=0.55, help="cruise speed 0..1")
    ap.add_argument("--headless", action="store_true", help="no window")
    ap.add_argument("--duration", type=float, default=0, help="stop after N s")
    ap.add_argument("--record", default=None, help="save annotated video, e.g. run.avi")
    ap.add_argument("--go", action="store_true", help="start un-paused (careful!)")
    args = ap.parse_args()

    if args.list:
        for i, w, h in list_cameras() or []:
            print(f"camera {i}: working ({w}x{h})")
        return

    cam = AdaptiveCamera(source=args.camera, width=args.width, height=args.height).start()
    lanes = LaneDetector()
    lights = None if args.no_lights else TrafficLightDetector()
    ped = None
    if args.detector != "off":
        ped = AsyncDetector(PedestrianDetector(args.detector, args.model))
    decide = Decision(base_speed=args.speed)
    motors = MotorLink(args.serial) if args.serial else None
    paused = not args.go
    show_mask = True
    writer = None
    os.makedirs("vision_captures", exist_ok=True)

    print("=" * 60)
    print("AEGIS-4 vision running (offline)")
    print(f"pedestrian engine: {ped.detector.engine if ped else 'off'}")
    print(f"motors: {'Arduino on ' + args.serial if motors else 'not connected (watch only)'}")
    print("Program starts PAUSED - press SPACE in the window to let the motors run.")
    print("=" * 60)

    t_start = time.monotonic()
    fps, t_prev, last_print = 0.0, time.monotonic(), 0.0
    try:
        while True:
            raw, enh, info = cam.read()
            h, w = raw.shape[:2]
            if ped:
                ped.submit(raw)          # detector uses true colours

            lane = lanes.detect(enh)     # lanes use the light-corrected image
            light = lights.detect(raw) if lights else "NONE"
            people, valid = ped.latest() if ped else ([], False)
            state, left, right = decide.update(lane, people, valid, light, w, h)

            if motors:
                if paused:
                    motors.send(0, 0)
                else:
                    motors.send(left, right)

            now = time.monotonic()
            fps = 0.9 * fps + 0.1 / max(1e-3, now - t_prev)
            t_prev = now

            view = enh.copy()
            lanes.draw(view, lane, show_mask)
            draw_people(view, people)
            if lights:
                lights.draw(view)
            draw_hud(view, state, left if not paused else 0, right if not paused else 0,
                     paused and motors is not None, info,
                     ped.detector.engine if ped else "off", ped.fps if ped else 0, fps, lane)

            if args.record:
                if writer is None:
                    writer = cv2.VideoWriter(args.record, cv2.VideoWriter_fourcc(*"MJPG"), 20, (w, h))
                writer.write(view)

            if args.headless:
                if now - last_print > 1.0:
                    last_print = now
                    print(f"[{now - t_start:5.1f}s] {state:<20} L {left:+.2f} R {right:+.2f} | "
                          f"lane err {lane.error:+.2f} {'both' if lane.both else 'one' if lane.found else 'none'} | "
                          f"people {len(people)} | light {light} | {fps:.0f} fps")
            else:
                cv2.imshow("AEGIS-4 vision  (SPACE motors, m mask, s save, q quit)", view)
                k = cv2.waitKey(1) & 0xFF
                if k in (ord("q"), 27):
                    break
                if k == ord(" "):
                    paused = not paused
                    print("motors", "PAUSED" if paused else "RUNNING")
                elif k == ord("m"):
                    show_mask = not show_mask
                elif k == ord("s"):
                    p = os.path.join("vision_captures", f"vision_{datetime.now():%Y%m%d_%H%M%S}.jpg")
                    cv2.imwrite(p, view)
                    print("saved", p)

            if args.duration and now - t_start > args.duration:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if motors:
            motors.close()               # always stop the wheels
        if ped:
            ped.stop()
        cam.stop()
        if writer:
            writer.release()
        if not args.headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
