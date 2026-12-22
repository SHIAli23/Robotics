#!/bin/bash
source "$(dirname "$(readlink -f "$0")")/pi_common.sh"
echo "Simulation of the robot on the traced track (no robot needed)"
python3 sim/watch_sim.py
pause_end
