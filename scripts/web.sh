#!/usr/bin/env bash
# Start the web console (drd_web) and open it in the browser.
#   scripts/web.sh                 # http://localhost:8080, also http://<this machine's IP>:8080
#   scripts/web.sh --restart       # stop the running console, then start it again
#   scripts/web.sh --stop          # stop the console
#   scripts/web.sh --port 8090
#   scripts/web.sh --local         # only from this machine (127.0.0.1)
# By default the console listens on all interfaces, so other computers on the network can open it
# (the firewall must allow TCP 8080). Anyone who can reach it can start and stop simulations.
# Ctrl+C stops the console; a simulation started from it keeps running (Stop it in the console
# or with scripts/stop_sim.sh). Stopping or restarting the console also leaves a simulation running.

source "$(dirname "$0")/env.sh"

# the server process itself (its `ros2 run` parent exits with it); anchored, see CLAUDE.md pitfalls
WEB="^/usr/bin/python3 \S*/install/drd_web/lib/drd_web/web( |$)"
stop_console() {
    pgrep -f "$WEB" > /dev/null || { echo "console was not running"; return 0; }
    pkill -INT -f "$WEB"
    for _ in $(seq 20); do
        pgrep -f "$WEB" > /dev/null || { echo "console stopped"; return 0; }
        sleep 0.5
    done
    pkill -9 -f "$WEB"
    echo "console killed (did not stop within 10 s)"
}
case "$1" in
    --stop) stop_console; exit 0 ;;
    --restart) shift; stop_console ;;
esac
ARGS=()
HOST=0.0.0.0
while [ $# -gt 0 ]; do
    case "$1" in
        --local) HOST=127.0.0.1 ;;
        --host) HOST="$2"; shift ;;
        *) ARGS+=("$1") ;;
    esac
    shift
done
ARGS+=(--host "$HOST")

# started from the desktop launcher (no terminal): keep the output in a log file
if [ ! -t 1 ]; then
    mkdir -p "$DRD_WS/logs/web"
    exec >> "$DRD_WS/logs/web/console.log" 2>&1
fi

PORT=8080
for ((i = 0; i < ${#ARGS[@]}; i++)); do
    [[ "${ARGS[i]}" == "--port" ]] && PORT="${ARGS[i + 1]}"
done
URL="http://localhost:$PORT"

if curl -fs -o /dev/null "$URL/api/config"; then
    echo "console already running on $URL"
    xdg-open "$URL" > /dev/null 2>&1 &
    exit 0
fi

(for _ in $(seq 40); do
    curl -fs -o /dev/null "$URL/api/config" && exec xdg-open "$URL" > /dev/null 2>&1
    sleep 0.25
done) &
[ "$HOST" = 127.0.0.1 ] || for ip in $(hostname -I); do
    case "$ip" in 172.17.*|*:*) ;; *) echo "from other computers: http://$ip:$PORT" ;; esac
done
exec ros2 run drd_web web "${ARGS[@]}"
