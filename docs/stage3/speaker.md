# Speaker: commands

The robot speaks through a Bluetooth speaker paired with the RDK X5: a JBL GO 2
(address 70:99:1C:9E:48:71) since 2026-12-17, a JBL Go 4 before that.
`ros/speaker_node.py` plays prepared clips from `sounds/` when
`scripts/pick_run.py` reports what it does (`/pick_run/event`), and when the
arm reports an emergency stop or an error. While it talks, it sets
`/speaker/talking`, and `ros/voice_node.py` ignores every command except
"stop". The microphone hears the speaker: in the echo test on 2026-12-15 it
recognised "banana", "cup", "cups" and "case" in the robot's own speech, and
the guard blocked all six.

The commands below were run on the board on 2026-12-15 (with the Go 4; pairing
the GO 2 on 2026-12-17 used the ones under "A new or different speaker"),
except `bluetoothctl disconnect` and `remove`, which would have cut off the
speaker in use. **Run
them on the board**, logged in as `sunrise`, unless the heading says *laptop*:

```bash
ssh sunrise@192.168.127.10
```

Over ssh, the sound commands (`pactl`, `paplay`) need
`XDG_RUNTIME_DIR=/run/user/1000` in front, as below. The ROS commands
(`ros2 ...`) need the ROS environment first:

```bash
source /opt/tros/humble/setup.bash
```

## Volume

Show the volume:

```bash
XDG_RUNTIME_DIR=/run/user/1000 pactl get-sink-volume bluez_sink.70_99_1C_9E_48_71.a2dp_sink
```

Set it until the next start (any percentage):

```bash
XDG_RUNTIME_DIR=/run/user/1000 pactl set-sink-volume bluez_sink.70_99_1C_9E_48_71.a2dp_sink 25%
```

A bit louder or quieter:

```bash
XDG_RUNTIME_DIR=/run/user/1000 pactl set-sink-volume bluez_sink.70_99_1C_9E_48_71.a2dp_sink +5%
XDG_RUNTIME_DIR=/run/user/1000 pactl set-sink-volume bluez_sink.70_99_1C_9E_48_71.a2dp_sink -5%
```

Mute and unmute (the same command switches between them), and show which it is:

```bash
XDG_RUNTIME_DIR=/run/user/1000 pactl set-sink-mute bluez_sink.70_99_1C_9E_48_71.a2dp_sink toggle
XDG_RUNTIME_DIR=/run/user/1000 pactl get-sink-mute bluez_sink.70_99_1C_9E_48_71.a2dp_sink
```

**For every start:** the speaker node sets the volume each time the speaker
connects, to the launch argument `speaker_volume` (35 %). Change its default
in `ros/sorter.launch.py`, or add `speaker_volume:=25` next to `speaker:=true`
in `scripts/dreamkeeper_boot.sh`. The speaker's own +/- buttons work too, but
only until the next start.

## Make the robot say something

Through the speaker node, so the echo guard is on (the clip names are the
file names in `sounds/`, without `.wav`):

```bash
ros2 topic pub --once -w 1 --keep-alive 1 /speaker/say std_msgs/msg/String "{data: got_it}"
```

Several clips in a row:

```bash
ros2 topic pub --once -w 1 --keep-alive 1 /speaker/say std_msgs/msg/String "{data: obj_cup bin_A}"
```

List the clips:

```bash
ls ~/dreamkeeper/sounds
```

Play a sound file directly, bypassing the speaker node, **only while the
voice runner is stopped**. The echo guard is off this way, so a word like
"cup" could start a sort:

```bash
XDG_RUNTIME_DIR=/run/user/1000 paplay -d bluez_sink.70_99_1C_9E_48_71.a2dp_sink /usr/share/sounds/alsa/Front_Center.wav
```

## Is the speaker working?

The speaker node's status (connected, talking, last clip):

```bash
ros2 topic echo --once /speaker/status --full-length
```

Whether it is talking right now (`true` while a clip plays and 1.5 s after):

```bash
ros2 topic echo /speaker/talking
```

Bluetooth: paired, trusted, connected?

```bash
bluetoothctl info 70:99:1C:9E:48:71
```

The sound outputs: the speaker is `bluez_sink.70_99_1C_9E_48_71.a2dp_sink`,
and the board's 3.5 mm jack is `alsa_output.platform-snd0.stereo-fallback`:

```bash
XDG_RUNTIME_DIR=/run/user/1000 pactl list short sinks
```

What the speaker node said (the log is written in chunks, so the newest lines
can show up minutes late; `/speaker/status` is live):

```bash
grep -E "speaker|said" ~/sorter_boot.log | tail -20
```

## Bluetooth

Reconnect (the speaker node also tries every 20 s by itself):

```bash
bluetoothctl connect 70:99:1C:9E:48:71
```

Disconnect:

```bash
bluetoothctl disconnect 70:99:1C:9E:48:71
```

**A new or different speaker.** Put it in pairing mode near the board, with
no phone connected to it. Then find its address by its name:

```bash
hcitool scan
```

Pair, trust (so it reconnects by itself) and connect, with its address:

```bash
bluetoothctl --timeout 20 scan on
bluetoothctl pair <address>
bluetoothctl trust <address>
bluetoothctl connect <address>
```

Then set its address as the default of the launch argument `speaker_mac` in
`ros/sorter.launch.py` (and the `mac` default in `ros/speaker_node.py`), copy
both to the board and restart the robot with all three lines of "Start, stop,
restart". The commands in this file use the speaker's address in two forms:
`70:99:1C:9E:48:71`, and `70_99_1C_9E_48_71` in the sink name.

Forget a speaker:

```bash
bluetoothctl remove <address>
```

## Change what it says (laptop)

The board has no internet and no speech engine, so the clips are made on the
laptop with Piper. Edit the phrases in `config/speech.json` (never the word
"stop", or anything that sounds like it), then, in the repository folder:

```bash
../rdk-x5-dreamkeeper-data/tts_venv/bin/python scripts/make_speech.py --voices ../rdk-x5-dreamkeeper-data/piper_voices
scp sounds/*.wav sunrise@192.168.127.10:~/dreamkeeper/sounds/
```

The speaker node reads the list of clips when it starts: restart the robot
after adding a new clip (see Start, stop, restart). Then run the echo test.

Setting Piper up again on another laptop:

```bash
python3 -m venv ../rdk-x5-dreamkeeper-data/tts_venv
../rdk-x5-dreamkeeper-data/tts_venv/bin/pip install piper-tts
../rdk-x5-dreamkeeper-data/tts_venv/bin/python -m piper.download_voices en_US-lessac-medium --data-dir ../rdk-x5-dreamkeeper-data/piper_voices
```

`sounds/` is not in git: the voice's training data has its own licence.

## Start, stop, restart

These run **on the board**. On the laptop, `systemctl` answers "Unit
dreamkeeper.service not loaded" (or "not found"): log in to the board first
with `ssh sunrise@192.168.127.10`, or use the one-line laptop version at the
end of this section.

Stop the voice-controlled robot (the runner, voice node and speaker; the arm
stops if it moves):

```bash
sudo systemctl stop dreamkeeper
```

Start or restart it: always all three lines, in this order. The boot script
starts the pipeline only once, when the service starts, and keeps a pipeline
that is already running. So `stop_sorter.sh` alone leaves the robot without
camera, sorter and speaker, and `systemctl start` does nothing while the
service still runs (2026-12-15: both happened):

```bash
sudo systemctl stop dreamkeeper
~/dreamkeeper/scripts/stop_sorter.sh
sudo systemctl start dreamkeeper
```

The same restart from the **laptop**, in one line (asks for the board's
password):

```bash
ssh -t sunrise@192.168.127.10 'sudo systemctl stop dreamkeeper; ~/dreamkeeper/scripts/stop_sorter.sh; sudo systemctl start dreamkeeper'
```

After 30 to 60 s the speaker says "Speaker connected." and "Sorter ready.".

Is it running?

```bash
systemctl status dreamkeeper --no-pager
```

Restart only the runner (`pick_run.py`), for example after copying a new
version, when it is **idle** (the last lines of `~/voice_run.log` show "voice
mode: say start ..." and nothing after). The boot script starts it again
after 5 s:

```bash
pkill -TERM -f "^python3 /home/sunrise/dreamkeeper/scripts/pick_run.py"
```

**After a start, wait for "Sorter ready."** before giving a command. "Speaker
connected." comes earlier, while the runner is still starting; a command said
in between is lost. Set the pendant's global speed to 25 % or less: above
that, every start ends with "The arm is not ready."

## Logs

```bash
tail -f ~/voice_run.log
tail -20 ~/dreamkeeper_boot.log
grep -E "voice|speaker" ~/sorter_boot.log | tail -20
```

`voice_run.log` is the runner's log (commands, checks, steps, stops).
`dreamkeeper_boot.log` is the boot script's. `sorter_boot.log` is the
pipeline's, with the voice and speaker nodes.

What the microphone hears, live:

```bash
ros2 topic echo /voice/heard
ros2 topic echo /voice/command
```

## Echo test

After any change to the clips or to where the speaker stands: plays every
clip while the voice node listens, and shows what the microphone recognised,
what the guard ignored, and what got through (there must be nothing). It
refuses to run while the runner is running:

```bash
sudo systemctl stop dreamkeeper
~/dreamkeeper/scripts/stop_sorter.sh
~/dreamkeeper/scripts/speaker_echo_test.sh
```

Then start the robot again (see above). Self-tests without ROS (event → clip
mapping, no clip that sounds like "stop"; the voice node's word matching):

```bash
python3 ~/dreamkeeper/ros/speaker_node.py --test
python3 ~/dreamkeeper/ros/voice_node.py --test
```

## Troubleshooting

| Problem | Command / fix |
|---|---|
| No sound at all | `bluetoothctl info 70:99:1C:9E:48:71` (Connected: yes?), then `bluetoothctl connect 70:99:1C:9E:48:71`; is the speaker switched on and not muted? |
| "Speaker connected." but no "Sorter ready." | the runner is still starting, or not running: `tail -5 ~/voice_run.log` |
| No camera view, no speaker, but the service is "active" | the pipeline was stopped on its own: restart with all three lines of Start, stop, restart |
| "start" does nothing | said before "Sorter ready.", or said while the robot was talking (only "stop" counts then): say it again |
| "The arm is not ready." | the pendant's global speed is above 25 %, or the arm is not enabled / in automatic mode: `tail -20 ~/voice_run.log` lists the checks |
| `ros2 topic ...` fails with `!rclpy.ok()` | `ros2 daemon stop; ros2 daemon start` |
| A "said" line is missing in `sorter_boot.log` | the log is written in chunks: check `ros2 topic echo --once /speaker/status --full-length` |
