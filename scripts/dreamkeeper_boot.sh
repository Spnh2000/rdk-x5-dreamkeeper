#!/bin/bash
# Voice-controlled sorter, started at power-on by config/dreamkeeper.service:
#   1. the route to the arm controller (a temporary address on eth0, set again at
#      every boot)
#   2. the USB microphone's capture volume
#   3. the pipeline with speech: camera, segmenter, sorter, arm state, bridge,
#      voice node (Vosk, command words only; ros/sorter.launch.py voice:=true),
#      speaker node (Bluetooth speaker, speaker:=true; the voice node ignores all
#      but "stop" while it talks). A pipeline already running is kept as it is:
#      stop it first (scripts/stop_sorter.sh) if it was started without these.
#   4. scripts/pick_run.py --voice --move --activate-gripper: activates the gripper
#      (inactive after every power-on: the fingers open and close once), then
#      waits for "start", "stop" or a class word (config/voice.json); restarted
#      if it ever exits
#
# Private settings (not in the repo): ~/.config/dreamkeeper/fr5.env on the board
#   FR5_IP=<arm controller address>
#   FR5_LOCAL_IP=<a free address for the board in the controller's network>
#   GLOBAL_PCT=25          # the global speed set on the pendant (automatic mode)
# The arm still has to be switched on, enabled and in automatic mode on the
# pendant (nothing here changes that), with someone at the emergency stop.
# Logs: ~/dreamkeeper_boot.log, ~/sorter_boot.log, ~/voice_run.log
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(dirname "$HERE")
LOG=$HOME/dreamkeeper_boot.log
exec >> "$LOG" 2>&1
echo "=== $(date) boot start"

ENV_FILE=$HOME/.config/dreamkeeper/fr5.env
if [ ! -f "$ENV_FILE" ]; then
    echo "missing $ENV_FILE"; exit 1
fi
set -a; source "$ENV_FILE"; set +a
GLOBAL_PCT=${GLOBAL_PCT:-25}

# 1. route to the controller: wait for the cable, then the temporary address
for i in $(seq 1 60); do
    ip link show eth0 2>/dev/null | grep -q "state UP" && break
    sleep 1
done
LOCAL_IP=$FR5_LOCAL_IP "$HERE/arm_route.sh" || echo "arm route not set (controller off?)"
# the route is lost whenever the link drops (cable, switch): set it again if so
( while sleep 10; do
      ip route show "$FR5_IP" | grep -q . || LOCAL_IP=$FR5_LOCAL_IP "$HERE/arm_route.sh"
  done ) &

# 2. microphone volume (the USB mic starts at 0 of 16)
amixer -c Device cset name='Mic Capture Volume' 14 >/dev/null 2>&1 || echo "mic volume not set"

# 3. pipeline with speech
set +u
source /opt/tros/humble/setup.bash
set -u
if ! pgrep -f '^[^ ]*python3? [^ ]*/ros2 launch .*sorter\.launch\.py' >/dev/null; then
    nohup setsid ros2 launch "$REPO/ros/sorter.launch.py" voice:=true speaker:=true \
        > "$HOME/sorter_boot.log" 2>&1 < /dev/null &
    echo "pipeline started"
fi
for i in $(seq 1 12); do
    timeout 10 ros2 topic echo --once /sorter/status >/dev/null 2>&1 && { echo "sorter up"; break; }
done

# 4. the voice-controlled runner, restarted if it exits
while true; do
    echo "$(date) voice runner start"
    python3 "$HERE/pick_run.py" --voice --move --activate-gripper \
        --global-pct "$GLOBAL_PCT" --max-global-pct "$GLOBAL_PCT" >> "$HOME/voice_run.log" 2>&1
    echo "$(date) voice runner exited ($?), again in 5 s"
    sleep 5
done
