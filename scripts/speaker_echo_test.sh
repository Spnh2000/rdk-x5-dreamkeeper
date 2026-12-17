#!/bin/bash
# Echo test for the robot's speaker (docs/stage3/speaker.md): plays every clip of
# sounds/ through ros/speaker_node.py while ros/voice_node.py listens, and shows
# what the microphone recognised, which commands the echo guard ignored, and
# whether any command got through to /voice/command (there must be none).
#
# Run on the RDK X5 with the voice runner STOPPED (the arm must not be able to
# act on what the microphone hears):
#   sudo systemctl stop dreamkeeper
#   ~/dreamkeeper/scripts/speaker_echo_test.sh
# Takes about 3 minutes. Logs: /tmp/echo_voice.log, /tmp/echo_spk.log, /tmp/echo_cmd.log
set -u
REPO=$(cd "$(dirname "$0")/.." && pwd)
if pgrep -f "scripts/pick_run.py" >/dev/null; then
    echo "pick_run.py is running: stop it first (sudo systemctl stop dreamkeeper)"; exit 1
fi
if pgrep -f "ros/voice_node.py|ros/speaker_node.py" >/dev/null; then
    echo "a voice or speaker node is already running: stop the pipeline first"
    echo "(~/dreamkeeper/scripts/stop_sorter.sh)"; exit 1
fi
set +u; source /opt/tros/humble/setup.bash; set -u
export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/run/user/$(id -u)}
cd "$REPO"
python3 ros/voice_node.py --ros-args -p mic:=plughw:CARD=Device,DEV=0 > /tmp/echo_voice.log 2>&1 &
V=$!
python3 ros/speaker_node.py > /tmp/echo_spk.log 2>&1 &
P=$!
trap 'kill $V $P 2>/dev/null' EXIT
for i in $(seq 1 40); do
    grep -q "microphone .* open" /tmp/echo_voice.log && grep -q "speaker connected" /tmp/echo_spk.log && break
    sleep 1
done
grep -q "speaker connected" /tmp/echo_spk.log || { echo "speaker not connected"; exit 1; }
timeout 400 ros2 topic echo /voice/command > /tmp/echo_cmd.log 2>&1 &
E=$!
sleep 4
python3 - "$REPO/sounds" <<'PY'
import os, sys, time, wave, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node("echo_test")
p = n.create_publisher(String, "/speaker/say", 10)
end = time.time() + 15
while p.get_subscription_count() == 0 and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
d = sys.argv[1]
for c in sorted(f[:-4] for f in os.listdir(d) if f.endswith(".wav") and f != "speaker_ready.wav"):
    with wave.open(os.path.join(d, c + ".wav")) as w:
        dur = w.getnframes() / w.getframerate()
    p.publish(String(data=c)); print("play", c, flush=True)
    time.sleep(dur + 3.0)
rclpy.shutdown()
PY
sleep 3
kill $E 2>/dev/null
echo "=== microphone heard / ignored"
grep -E "heard|ignored|command:" /tmp/echo_voice.log | sed 's/^\[INFO\] \[[0-9.]*\] \[voice\]: //'
echo "=== commands that got through to /voice/command (must be none)"
grep data /tmp/echo_cmd.log || echo none
