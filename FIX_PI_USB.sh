#!/bin/bash
# Raspberry Pi: run ONCE (no internet needed). Keeps other Linux programs away from the Arduino's USB port.
#   ModemManager = looks for phone modems and may talk to every new /dev/ttyACM port at its own speed
#   brltty       = braille displays, can take over USB serial chips
# Undo: sudo systemctl unmask ModemManager && sudo rm /etc/udev/rules.d/99-robot-arduino.rules
echo "=== services that can disturb the Arduino ==="
for s in ModemManager brltty; do
  if systemctl list-unit-files "$s.service" 2>/dev/null | grep -q "^$s.service"; then
    echo "$s: installed, was $(systemctl is-active $s) -> switching it off"
    sudo systemctl disable --now "$s.service" 2>/dev/null
    sudo systemctl mask "$s.service" 2>/dev/null
  else
    echo "$s: not installed (fine)"
  fi
done
echo "=== USB rule for the Arduino (never a modem, never sleep) ==="
sudo tee /etc/udev/rules.d/99-robot-arduino.rules >/dev/null <<'R'
SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="2341|2a03|1a86", ENV{ID_MM_DEVICE_IGNORE}="1", ATTR{power/control}="on"
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341|2a03|1a86", ENV{ID_MM_PORT_IGNORE}="1"
R
sudo udevadm control --reload
echo "DONE. Now unplug the Arduino's USB cable, wait 3 s, plug it in again."
[ "$1" = "--no-pause" ] || read -r -p "Press Enter to close..." _
