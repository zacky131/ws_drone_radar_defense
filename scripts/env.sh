#!/usr/bin/env bash
# Source this before building or launching anything for ws_drone_radar_defense:
#   source ~/ws_drone_radar_defense/scripts/env.sh
#
# ~/.bashrc puts Linuxbrew (Python 3.14) ahead of /usr/bin, but ROS 2 Jazzy and
# PX4 need the system Python 3.12. Strip Linuxbrew from PATH for this shell only.

PATH=$(printf "%s" "$PATH" | tr ":" "\n" | grep -v "/home/linuxbrew/" | paste -sd ":" -)
export PATH
unset HOMEBREW_PREFIX HOMEBREW_CELLAR HOMEBREW_REPOSITORY

export PX4_DIR="$HOME/PX4-Autopilot"
export DRD_WS="$HOME/ws_drone_radar_defense"
# pins /usr/bin/python3 for CMake (a uv python3.12 in ~/.local/bin would win otherwise)
export COLCON_DEFAULTS_FILE="$DRD_WS/ros2_ws/colcon_defaults.yaml"

source /opt/ros/jazzy/setup.bash
[ -f "$HOME/ws_offboard_control/install/setup.bash" ] && source "$HOME/ws_offboard_control/install/setup.bash"
[ -f "$DRD_WS/ros2_ws/install/setup.bash" ] && source "$DRD_WS/ros2_ws/install/setup.bash"

if [ "$(command -v python3)" != "/usr/bin/python3" ]; then
    echo "[env.sh] WARNING: python3 is $(command -v python3), expected /usr/bin/python3" >&2
fi
