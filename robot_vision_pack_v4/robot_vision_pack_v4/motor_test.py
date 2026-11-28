"""
motor_test.py - checks the laptop -> Arduino -> motors link WITHOUT the camera.
Lift the robot first! It drives each direction for 2 seconds and prints what the Arduino says.

  py -3.12 motor_test.py --port COM5      (or double-click 7_MOTOR_TEST.bat)
"""
import argparse
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("pyserial missing - run 0_INSTALL.bat")

ap = argparse.ArgumentParser()
ap.add_argument("--port", default="COM5")
ap.add_argument("--speed", type=int, default=130)
a = ap.parse_args()

print("Ports on this laptop:")
for p in serial.tools.list_ports.comports():
    print("  ", p.device, "-", p.description)
print()
try:
    ser = serial.Serial(a.port, 115200, timeout=0.05)
except Exception as e:
    if "denied" in str(e).lower():
        sys.exit(f"!! {a.port} is busy. Close the Arduino IDE / Serial Monitor and the robot program, then try again.")
    sys.exit(f"!! Cannot open {a.port}: {e}\n   Check the port number in SETTINGS.bat (see the list above).")

print("Port open, waiting for the Arduino to restart...")
time.sleep(2.5)
start = ser.read(500).decode(errors="replace").strip()
print("Arduino says:", start or "(nothing)")
if "READY" not in start:
    print("!! No READY message. The Arduino probably does NOT have robot_vision.ino (v4) on it.")
    print("   Upload robot_vision_pack_v4\\robot_vision\\robot_vision.ino with the Arduino IDE, close the IDE, try again.")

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
            if extra and not extra.startswith("D "):
                print("   Arduino says:", extra)
        ser.write(b"S\n")
        time.sleep(0.8)
finally:
    ser.write(b"S\n")
    ser.close()
print("\nDone. Did all 4 movements happen?")
print("  YES -> motors + Arduino are fine; the problem is in the camera program -> send a screenshot of its black window.")
print("  NO  -> battery / motor driver power, or wrong code on the Arduino (see READY above).")
