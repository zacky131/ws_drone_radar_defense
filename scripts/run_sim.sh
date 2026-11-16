#!/usr/bin/env bash
# Start the simulation: Gazebo + N PX4 SITL + agent + camera bridge + RViz2 + QGC.
#   ./run_sim.sh                      # 3 vehicles, all windows (demo)
#   ./run_sim.sh n:=4 headless:=true  # no windows, NAV_DLL_ACT=0
# Arguments are passed to: ros2 launch drd_bringup sim.launch.py
# Ctrl+C stops everything; scripts/stop_sim.sh cleans up leftovers.

source "$(dirname "$0")/env.sh"

# anchored at the start of the command line, so shells that merely mention these don't match
RUNNING="^\S*px4_sitl_default/bin/px4 |^gz sim |^MicroXRCEAgent udp4 -p 8888"
if pgrep -f "$RUNNING" > /dev/null; then
    echo "A simulation is already running (PX4, Gazebo or the agent). Stop it first: scripts/stop_sim.sh" >&2
    pgrep -af "$RUNNING" >&2
    exit 1
fi

exec ros2 launch drd_bringup sim.launch.py "$@"
