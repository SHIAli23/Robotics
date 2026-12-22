# ===== Raspberry Pi settings - change these once, all the other .sh files use them =====
# (open with the Text Editor: right-click -> Text Editor)

# Arduino port: auto = finds it by itself (the Elegoo Uno is usually /dev/ttyUSB0)
PORT=auto
# what to follow: track (competition road) / white / black / color / none
TAPE=track
# traffic lights: paper (drawn card) / glow (real LED lights) / model (only the trained model)
LIGHTS=paper
# camera: auto (= the ribbon camera on the Pi) / pi / 0 (USB webcam)
CAM=auto
# the Pi is slow / the picture freezes: LITE=--lite
LITE=
# robot WITHOUT a screen (3_DRIVE_NO_SCREEN.sh): seconds after start-up before it drives by itself
START_DELAY=10
