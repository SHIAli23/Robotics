"""
motor_test.py - checks the laptop -> Arduino -> motors link WITHOUT the camera.
Lift the robot first! It drives each direction for 2 seconds and prints what the Arduino says.

  Pi:     bash 7_MOTOR_TEST.sh              laptop: double-click 7_MOTOR_TEST.bat
  by hand: python3 motor_test.py [--port /dev/ttyUSB0 | COM5]     (finds the Arduino by itself)
"""
import argparse
import os
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("pyserial missing - run 0_INSTALL.bat")

ap = argparse.ArgumentParser()
ap.add_argument("--port", default="auto")
ap.add_argument("--speed", type=int, default=130)
a = ap.parse_args()

print("Ports on this computer:")
for p in serial.tools.list_ports.comports():
    print("  ", p.device, "-", p.description)
print()
if a.port.lower() == "auto":
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from vision_drive import find_arduino_port
    a.port = find_arduino_port("auto")
    if a.port is None:
        sys.exit("!! Arduino not found - plug its USB cable in.")
    print("Arduino found on", a.port)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vision_drive import open_arduino
try:
    ser = open_arduino(a.port, timeout=0.05, check=False)
except Exception as e:
    if "permission denied" in str(e).lower() and sys.platform.startswith("linux"):
        sys.exit(f"!! {a.port}: no permission. Run 0_INSTALL_PI.sh once, then restart the Pi.")
    if "denied" in str(e).lower() or "busy" in str(e).lower():
        sys.exit(f"!! {a.port} is busy. Close the Arduino IDE / Serial Monitor and the robot program, then try again.")
    sys.exit(f"!! Cannot open {a.port}: {e}\n   Check the port number in SETTINGS.bat (see the list above).")

print("Port open, waiting for the Arduino to restart...")
time.sleep(2.5)
time.sleep(2.0)                                     # v8 also measures the gyro zero point at start
start = ser.read(2000).decode(errors="replace").strip()
print("Arduino says:", start or "(nothing)")
if "READY" not in start:
    print("!! No READY message. The Arduino probably does NOT have robot_vision.ino (v8) on it.")
    print("   Upload robot_vision/robot_vision.ino with the Arduino IDE (from the laptop), close the IDE, try again.")

s = a.speed
steps = [("FORWARD", s, s), ("BACKWARD", -s, -s), ("TURN LEFT", -s, s), ("TURN RIGHT", s, -s)]
try:
    for name, l, r in steps:
        print(f"\n{name}  (M {l} {r}) for 2 s ...")
        t0 = time.time()
        while time.time() - t0 < 2.0:
            ser.write(f"M {l} {r}\n".encode())          # keep sending, like the real program (watchdog)
            time.sleep(0.05)
            extra = ser.read(200).decode(errors="replace").strip()
            extra = "\n".join(x for x in extra.splitlines() if not x.startswith(("D ", "I ")))
            if extra:
                print("   Arduino says:", extra)
        ser.write(b"S\n")
        time.sleep(0.8)
finally:
    ser.write(b"S\n")
    ser.close()
print("\nDone. Did all 4 movements happen?")
print("  YES -> motors + Arduino are fine; the problem is in the camera program -> send a screenshot of its black window.")
print("  NO  -> battery / motor driver power, or wrong code on the Arduino (see READY above).")
