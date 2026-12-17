#!/bin/bash
# Stop the sorter started with ros/sorter.launch.py (camera, segmenter, sorter, arm
# state, bridge, voice, speaker).
#
# Ctrl-C on a foreground `ros2 launch` is enough. This script is for a launch
# running in the background: SIGINT to `ros2 launch` (it forwards it to the
# nodes), then SIGINT / SIGTERM / SIGKILL to whatever is left. The segmenter's
# decode worker exits by itself when its parent is gone.
launch='^[^ ]*python3? [^ ]*/ros2 launch .*sorter\.launch\.py'
nodes='^[^ ]*python3? [^ ]*(imx708_cam_node|segmenter_node|sorter_node|fr5_state_node|fr5_bridge_node|voice_node|speaker_node)\.py'

wait_gone() {  # wait_gone <pattern> <seconds>
    local i
    for ((i = 0; i < $2 * 2; i++)); do
        pgrep -f "$1" >/dev/null || return 0
        sleep 0.5
    done
    return 1
}

if pgrep -f "$launch" >/dev/null; then
    echo "stopping ros2 launch ..."
    pkill -INT -f "$launch"
    wait_gone "$launch|$nodes" 10
fi
for sig in INT TERM KILL; do
    pgrep -f "$nodes" >/dev/null || break
    echo "sending SIG$sig to leftover nodes:"
    pgrep -af "$nodes" | cut -c1-100
    pkill -$sig -f "$nodes"
    wait_gone "$nodes" 5
done
if pgrep -f "$launch" >/dev/null; then
    pkill -TERM -f "$launch"
    wait_gone "$launch" 5 || pkill -KILL -f "$launch"
fi
if pgrep -af "$launch|$nodes"; then
    echo "some processes are still running (see above)"
    exit 1
fi
echo "sorter stopped"
