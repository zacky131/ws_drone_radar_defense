#!/usr/bin/env bash
# Kill leftover simulation processes (PX4 SITL, Gazebo, agent, camera bridge, viz nodes).
# Patterns are anchored at the start of the command line, so shells that merely mention them
# (e.g. a monitoring loop) are not matched. The web console (drd_web) is left running.

PATTERNS="^\S*px4_sitl_default/bin/px4 |^gz sim |^MicroXRCEAgent udp4 -p 8888|^\S*ros_gz_bridge/parameter_bridge |^/usr/bin/python3 \S*/install/drd_\w+/lib/drd_(bringup|control|fusion|sensors|target|viz|world)/\w+"
pkill -f "$PATTERNS" 2>/dev/null
sleep 2
pkill -9 -f "$PATTERNS" 2>/dev/null
pgrep -af "$PATTERNS" || echo "simulation stopped"
