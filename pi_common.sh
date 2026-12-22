# used by all the .sh files: go to this folder, load SETTINGS.sh, use the robot's Python
cd "$(dirname "$(readlink -f "$0")")" || exit 1
source ./SETTINGS.sh
if [ -f "$HOME/robotenv/bin/activate" ]; then
  source "$HOME/robotenv/bin/activate"
else
  echo "!! The robot programs are not installed yet - run 0_INSTALL_PI.sh first (needs internet)."
fi
export QT_QPA_PLATFORM=xcb          # OpenCV windows on the Pi desktop
[ -f "$HOME/robotenv/constraints.txt" ] && export PIP_CONSTRAINT="$HOME/robotenv/constraints.txt"   # never numpy 2
pause_end() { echo; read -r -p "Press Enter to close this window..." _; }
