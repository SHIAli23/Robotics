"""
pi_link_test.py - finds out WHY the Arduino goes quiet on the Raspberry Pi. The wheels do NOT move.
Run:  bash PI_LINK_TEST.sh      -> writes link_report.txt (send this file)

Three tests: A only listen, B only listen with DTR off, C listen + send "S" 20x per second (like the robot program).
"""
import argparse
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from vision_drive import LinuxSerial, find_arduino_port

ap = argparse.ArgumentParser()
ap.add_argument("--port", default="auto")
ap.add_argument("--seconds", type=float, default=35)
a = ap.parse_args()
if not sys.platform.startswith("linux"):
    sys.exit("This test is only for the Raspberry Pi. On the laptop use 8_SENSOR_CHECK.bat")
report = open(os.path.join(HERE, "link_report.txt"), "w")


def say(*x):
    t = " ".join(str(v) for v in x)
    print(t, flush=True)
    report.write(t + "\n")
    report.flush()


def sh(cmd):
    try:
        r = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=10)
        return (r.stdout + r.stderr).strip()
    except Exception as e:
        return str(e)


def usb_log():
    return sh("(dmesg 2>/dev/null || sudo -n dmesg) | grep -iE 'usb|acm|ttyUSB|voltage|over-current'").splitlines()


def test(name, dtr, send):
    say(f"\n=== {name} ===")
    log0 = len(usb_log())
    out = dict(name=name, quiet_at=None, restarts=0, lost=False, back=False, total=0, garbage=False, error=False)
    try:
        s = LinuxSerial(port, 0, dtr)
    except Exception as e:
        say("cannot open the port:", e)
        out["error"] = True
        return out
    t0 = last_rx = last_tx = time.time()
    rx, bad, sec, per_s = b"", 0, 0, 0
    while time.time() - t0 < a.seconds:
        now = time.time()
        try:
            if send and now - last_tx >= 0.05:
                s.write(b"S\n")
                last_tx = now
            new = s.read(s.in_waiting)
        except Exception as e:
            say(f"{now - t0:5.1f} s  USB LOST: {e}")
            out["lost"] = True
            break
        if new:
            if out["quiet_at"] is not None:
                say(f"{now - t0:5.1f} s  data is back by itself")
                out["quiet_at"], out["back"] = None, True
            last_rx = now
            out["total"] += len(new)
            per_s += len(new)
            bad += sum(1 for b in new if not (32 <= b < 127 or b in (10, 13)))
            *lines, rx = (rx + new).split(b"\n")
            for ln in lines:
                t = ln.decode(errors="replace").strip()
                if "STARTING" in t:
                    out["restarts"] += 1
                if t and not t.startswith(("D ", "I ")):
                    say(f"{now - t0:5.1f} s  Arduino: {t[:90]}")
        elif out["quiet_at"] is None and now - last_rx > (3 if out["total"] else 8):
            out["quiet_at"] = last_rx - t0
            say(f"{now - t0:5.1f} s  QUIET - last data at {last_rx - t0:.1f} s.  >>> Is the TX light still blinking? <<<")
        if int(now - t0) // 5 > sec:
            sec += 1
            say(f"{sec * 5:5d} s  {per_s / 5:.0f} bytes per second")
            per_s = 0
        time.sleep(0.01)
    out["garbage"] = out["total"] > 0 and bad > 0.2 * out["total"]
    s.close()
    new_log = usb_log()[log0:]
    if new_log:
        say("Linux USB messages during this test:")
        for ln in new_log[-12:]:
            say("   ", ln)
    return out


port = find_arduino_port(a.port)
if port is None:
    say("Arduino NOT found. lsusb:\n" + sh("lsusb"))
    sys.exit(1)
say("LINK TEST", time.strftime("%Y-%m-%d %H:%M"), " port", port)
for title, cmd in (("system", "uname -r; grep PRETTY /etc/os-release"),
                   ("Pi power (0x0 = fine)", "vcgencmd get_throttled"),
                   ("USB devices", "lsusb"),
                   ("ModemManager / brltty (should be inactive)", "systemctl is-active ModemManager brltty"),
                   ("programs using the port now (should be empty)", f"fuser -v {port}"),
                   ("last USB messages", "(dmesg 2>/dev/null || sudo -n dmesg) | grep -iE 'usb|acm|voltage' | tail -15")):
    say(f"--- {title}\n{sh(cmd)}")

res = [test("A: only listen", True, False),
       test("B: only listen, DTR off", False, False),
       test("C: listen + send commands", True, True)]

say("\n================ RESULT ================")
for r in res:
    txt = ("COULD NOT OPEN" if r["error"] else "USB LOST" if r["lost"] else "NO DATA AT ALL" if not r["total"] else
           "GARBAGE" if r["garbage"] else f"QUIET after {r['quiet_at']:.0f} s" if r["quiet_at"] is not None else "OK")
    say(f"{r['name']:<28} {txt}   (Arduino starts seen: {r['restarts']})")
A, B, C = res
q = [r["error"] or r["lost"] or not r["total"] or r["garbage"] or r["quiet_at"] is not None for r in res]
if any(r["error"] for r in res):
    say("-> The port could not be opened: other program using it, or no permission (restart the Pi after the install).")
elif any(r["lost"] for r in res):
    say("-> The Arduino disappeared from USB: cable, USB port or power / short circuit. Not the Python code.")
elif max(r["restarts"] for r in res) > 1:
    say("-> The Arduino RESTARTS during a test: read the 'RESTARTED' lines above (power dip / frozen sensor wire).")
elif not any(q):
    say("-> The USB link is fine in all 3 tests. The problem is in another part (camera / detector / motors power).")
elif q[0] and not q[1]:
    say("-> Works only with DTR off (reset circuit of this Arduino).")
elif q[1] and not q[0] and not q[2]:
    say("-> Works with DTR on, fails with DTR off. The new vision_drive.py uses DTR on.")
elif q[2] and not q[0]:
    say("-> Only fails when the Pi SENDS commands.")
else:
    say("-> Goes quiet in every way. TX light still blinking = Pi / USB side. TX light off = the Arduino is frozen")
    say("   (then unplug both sensors and run this again).")
say("Report saved: link_report.txt")
