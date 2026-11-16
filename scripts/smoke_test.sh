#!/usr/bin/env bash
# Smoke test: N headless PX4 SITL x500_gimbal instances in one Gazebo world,
# uXRCE-DDS agent, then check Gazebo models and ROS 2 topics, then clean up.
#   ./smoke_test.sh [N=4]

N=${1:-4}
source "$(dirname "$0")/env.sh"
LOG=$DRD_WS/logs/smoke_test
mkdir -p "$LOG"

cleanup() {
    # [x] brackets stop the patterns from matching a shell whose command line contains them
    pkill -f "[p]x4_sitl_default/bin/px4" 2>/dev/null
    pkill -f "[M]icroXRCEAgent udp4 -p 8888" 2>/dev/null
    pkill -f "[g]z sim -" 2>/dev/null
    sleep 2
    pkill -9 -f "[p]x4_sitl_default/bin/px4|[g]z sim -|[M]icroXRCEAgent udp4 -p 8888" 2>/dev/null
}
trap cleanup EXIT
cleanup

MicroXRCEAgent udp4 -p 8888 < /dev/null > "$LOG/agent.log" 2>&1 &

cd "$PX4_DIR"
for i in $(seq 0 $((N - 1))); do
    HEADLESS=1 PX4_GZ_WORLD=default PX4_SYS_AUTOSTART=4019 PX4_SIM_MODEL=gz_x500_gimbal \
    PX4_GZ_MODEL_POSE="0,$((i * 3)),0.2,0,0,0" \
        ./build/px4_sitl_default/bin/px4 -d -i "$i" < /dev/null > "$LOG/px4_$i.log" 2>&1 &
    # first instance starts the Gazebo server; give it time before spawning the rest
    [ "$i" -eq 0 ] && sleep 15 || sleep 4
done
sleep 15

echo "== Gazebo models"
timeout 10 gz model --list 2>/dev/null | grep -E "x500" || echo "no x500 models found"

echo "== PX4 instances ready"
for i in $(seq 0 $((N - 1))); do
    if grep -q "Ready for takeoff" "$LOG/px4_$i.log"; then echo "px4 -i $i: ready"; else echo "px4 -i $i: NOT ready"; tail -3 "$LOG/px4_$i.log"; fi
done

echo "== ROS 2 vehicle_status topics"
timeout 15 ros2 topic list 2>/dev/null | grep -E "vehicle_status" | sort

echo "== sample: vehicle 1 local position"
LP=$(timeout 15 ros2 topic list 2>/dev/null | grep -E "^/px4_1/fmu/out/vehicle_local_position(_v[0-9]+)?$" | head -1)
echo "topic: ${LP:-not found}"
[ -n "$LP" ] && timeout 5 ros2 topic echo --once "$LP" 2>/dev/null | grep -E "^(x|y|z|xy_valid|z_valid):" || echo "no data"
