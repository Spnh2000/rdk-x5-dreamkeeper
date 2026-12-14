#!/bin/bash
# The whole demo with one command, on the laptop:
#   1. the board's route to the arm controller (it is lost when the cable drops)
#   2. the board pipeline (camera, segmenter, sorter, arm state, bridge), if it
#      is not running yet
#   3. RViz on this screen (viz/run_viz.sh)
#   4. the sorting loop on the board, in this terminal: it shows what it sees,
#      waits for "go", then picks and sorts every pickable object one after
#      another until none is left (scripts/pick_run.py --loop)
#
# Before: arm switched on, enabled, automatic mode, no error, gripper active;
# global speed set on the pendant; operator at the emergency stop.
#
#   scripts/sort_demo.sh                       # all classes
#   CLASSES=cup,rpi_case,rdkx5_case,ruler scripts/sort_demo.sh
#   GLOBAL_PCT=20 scripts/sort_demo.sh         # the pendant's global speed (default 15)
#
# Private settings (not in this repo): ~/.config/dreamkeeper/fr5.env with
#   FR5_IP=<arm controller address>
#   FR5_LOCAL_IP=<a free address for the board in the controller's network>
# Ctrl+C in the loop stops the arm. The pipeline keeps running afterwards
# (stop it on the board with ~/dreamkeeper/scripts/stop_sorter.sh).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(dirname "$HERE")
BOARD=${BOARD:-sunrise@192.168.127.10}
ENV_FILE=${ENV_FILE:-$HOME/.config/dreamkeeper/fr5.env}
GLOBAL_PCT=${GLOBAL_PCT:-15}
CLASSES=${CLASSES:-cup,rpi_case,rdkx5_case,ruler,banana}

if [ ! -f "$ENV_FILE" ]; then
    echo "missing $ENV_FILE (FR5_IP=..., FR5_LOCAL_IP=...)" >&2
    exit 1
fi
# shellcheck disable=SC1090
source "$ENV_FILE"
: "${FR5_IP:?FR5_IP not set in $ENV_FILE}" "${FR5_LOCAL_IP:?FR5_LOCAL_IP not set in $ENV_FILE}"

if ! ip -4 -o addr | grep -q ' 192\.168\.127\.'; then
    echo "this laptop has no address on the board's network (192.168.127.0/24); add one, e.g.:" >&2
    echo "  nmcli device modify <cable interface> +ipv4.addresses 192.168.127.100/24" >&2
    exit 1
fi

# one SSH connection for all steps: the password is asked at most once
CTL=$(mktemp -u /tmp/dk-ssh-XXXXXX)
SSH=(ssh -o ControlMaster=auto -o ControlPath="$CTL" -o ControlPersist=900 "$BOARD")
cleanup() { ssh -o ControlPath="$CTL" -O exit "$BOARD" 2>/dev/null || true; }
trap cleanup EXIT

echo "== 1. route to the arm controller"
"${SSH[@]}" "FR5_IP=$FR5_IP LOCAL_IP=$FR5_LOCAL_IP ~/dreamkeeper/scripts/arm_route.sh"

echo "== 2. board pipeline"
"${SSH[@]}" bash -s <<EOF
if pgrep -f '^[^ ]*python3? [^ ]*/ros2 launch .*sorter\.launch\.py' >/dev/null; then
    echo "already running"
else
    FR5_IP=$FR5_IP nohup setsid bash -c "source /opt/tros/humble/setup.bash && exec ros2 launch ~/dreamkeeper/ros/sorter.launch.py" > ~/sorter.log 2>&1 < /dev/null &
    echo "started (log ~/sorter.log)"
fi
source /opt/tros/humble/setup.bash >/dev/null 2>&1
# the ros2 command alone needs a few seconds to start on the board: 15 s per try
for i in \$(seq 1 6); do
    echo "  waiting for the sorter's status (try \$i of 6)"
    timeout 15 ros2 topic echo --once /sorter/status >/dev/null 2>&1 && { echo "sorter running"; exit 0; }
done
echo "no sorter status after 90 s: see ~/sorter.log on the board" >&2
exit 1
EOF

echo "== 3. RViz"
if pgrep -f '^/opt/ros/humble/lib/rviz2/rviz2 -d .*dreamkeeper\.rviz' >/dev/null; then
    echo "already open"
else
    (setsid "$REPO/viz/run_viz.sh" > /tmp/dreamkeeper_viz.log 2>&1 < /dev/null &)
    echo "starting (log /tmp/dreamkeeper_viz.log)"
fi

echo "== 4. sorting loop (on the board)"
"${SSH[@]}" -t "source /opt/tros/humble/setup.bash && cd ~/dreamkeeper/scripts && \
    FR5_IP=$FR5_IP python3 pick_run.py --loop --move --classes $CLASSES \
    --global-pct $GLOBAL_PCT --max-global-pct $GLOBAL_PCT"
