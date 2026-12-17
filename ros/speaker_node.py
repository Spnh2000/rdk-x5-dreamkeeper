#!/usr/bin/env python3
"""The robot's voice: a Bluetooth speaker (JBL GO 2) driven from the RDK X5.

Plays prepared speech clips and tones (sounds/<name>.wav, made on the laptop by
scripts/make_speech.py from config/speech.json) through PulseAudio's Bluetooth
sink with paplay.

In:   /pick_run/event   std_msgs/String JSON {"event": ...} from scripts/pick_run.py:
                        ready, command, starting, pick, move, holding, missed,
                        sorted, failed, set_aside, paused, resumed, done, halted
      /fr5/state        emergency stop and controller errors, said once when
                        they appear
      /speaker/say      std_msgs/String: clip names from sounds/, separated by
                        spaces (e.g. "obj_cup bin_A"), for tests and other nodes
Out:  /speaker/talking  std_msgs/Bool, latched: true from just before a sound
                        until tail_s after it. ros/voice_node.py ignores every
                        command but "stop" meanwhile, so the robot does not obey
                        its own voice ("Okay. Sorting the cups." contains "cups").
      /speaker/status   std_msgs/String JSON, 1 Hz: connected, sink, talking,
                        queue length, last clip

No clip may sound like "stop": the voice node acts on "stop" at once, even while
the speaker talks, because stopping is always safe.

Connection: the speaker is paired and trusted once (bluetoothctl pair / trust).
While its sink is missing, the node runs `bluetoothctl connect <mac>` every
reconnect_s and drops what it is asked to say; /speaker/status shows
"connected": false. Bluetooth audio lags about 0.2 s; every clip starts with
silence (lead_s in config/speech.json) because the sink wakes from idle with a
short gap. Nothing here is needed for the robot to work or to stop.

Parameters: mac (70:99:1C:9E:48:71), sounds_dir (../sounds), volume_pct (35; set at every connect),
tail_s (1.5), beep_moves (true), reconnect_s (20).

    python3 ros/speaker_node.py --test      # event -> clip mapping, no ROS
    ros2 topic pub --once /speaker/say std_msgs/String "data: 'ready'"
"""
import collections
import json
import os
import signal
import subprocess
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ALL_CLASSES = {"cup", "banana", "rpi_case", "rdkx5_case", "ruler"}
CASES = {"rpi_case", "rdkx5_case"}
OK_CLASSES = {"cup", "banana", "ruler"}     # "Okay. Sorting the ..." clips


def clips_for(ev, beep_moves=True):
    """(clip names, urgent) for one /pick_run/event message. Urgent clips cut
    off what is playing and empty the queue."""
    k = ev.get("event")
    reason = str(ev.get("reason", ""))
    if k == "command":
        cl = set(ev.get("classes") or [])
        if cl >= ALL_CLASSES:
            return ["ok_all"], False
        if cl and cl <= CASES:
            return ["ok_cases"], False
        if len(cl) == 1 and cl <= OK_CLASSES:
            return ["ok_" + cl.pop()], False
        return ["ok"], False
    if k == "pick":
        return ["obj_%s" % ev.get("cls"), "bin_%s" % ev.get("bin")], False
    if k == "move":
        return (["beep"] if beep_moves else []), False
    if k == "failed":                       # "missed" was said at the close step
        return (["dropped"] if ev.get("kind") == "dropped" else []), False
    if k == "done":
        return (["done_left"] if ev.get("skipped") else ["done"]), False
    if k == "halted":
        if reason == "interrupted":         # pick_run itself was stopped (service restart)
            return [], False
        return (["not_ready"] if reason.startswith("not ready") else ["halted"]), True
    simple = {"ready": "ready", "starting": "starting", "holding": "got_it",
              "missed": "missed", "sorted": "chime", "set_aside": "set_aside",
              "resumed": "resumed"}
    if k in simple:
        return [simple[k]], False
    if k == "paused":
        return ["paused"], True
    return [], False


def _self_test():
    cases = [({"event": "command", "classes": sorted(ALL_CLASSES)}, (["ok_all"], False)),
             ({"event": "command", "classes": ["rpi_case", "rdkx5_case"]}, (["ok_cases"], False)),
             ({"event": "command", "classes": ["cup"]}, (["ok_cup"], False)),
             ({"event": "command", "classes": ["rpi_case"]}, (["ok_cases"], False)),
             ({"event": "command", "classes": ["cup", "ruler"]}, (["ok"], False)),
             ({"event": "pick", "cls": "cup", "bin": "A"}, (["obj_cup", "bin_A"], False)),
             ({"event": "move", "step": "down"}, (["beep"], False)),
             ({"event": "failed", "kind": "missed"}, ([], False)),
             ({"event": "failed", "kind": "dropped"}, (["dropped"], False)),
             ({"event": "done", "sorted": 3, "skipped": 0}, (["done"], False)),
             ({"event": "done", "sorted": 3, "skipped": 1}, (["done_left"], False)),
             ({"event": "halted", "reason": "not ready"}, (["not_ready"], True)),
             ({"event": "halted", "reason": "controller error [1, 32]"}, (["halted"], True)),
             ({"event": "halted", "reason": "interrupted"}, ([], False)),
             ({"event": "paused"}, (["paused"], True)),
             ({"event": "unknown"}, ([], False))]
    ok = True
    for ev, want in cases:
        got = clips_for(ev)
        ok &= got == want
        print("%-62s -> %-26s %s" % (json.dumps(ev), got, "ok" if got == want else "FAIL"))
    with open(os.path.join(os.path.dirname(HERE), "config", "speech.json")) as f:
        clips = set(json.load(f)["clips"]) | {"beep", "chime"}
    used = {"speaker_ready", "estop", "arm_error"}
    for ev, _ in cases:
        used |= set(clips_for(ev)[0])
    used |= {"obj_" + c for c in ALL_CLASSES} | {"bin_" + b for b in "ABCD"}
    used |= {"ok_" + c for c in OK_CLASSES}
    missing = sorted(used - clips)
    ok &= not missing
    print("clips used but not in config/speech.json:", missing or "none")
    words = ("stop", "stopp", "top ")
    with open(os.path.join(os.path.dirname(HERE), "config", "speech.json")) as f:
        texts = json.load(f)["clips"]
    bad = [n for n, t in texts.items() if any(w in t.lower() for w in words)]
    ok &= not bad
    print("clips that sound like stop:", bad or "none")
    print("self-test", "passed" if ok else "FAILED")
    return ok


def make_node():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool, String

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class Speaker(Node):
        def __init__(self):
            super().__init__("speaker")
            for name, default in (("mac", "70:99:1C:9E:48:71"),
                                  ("sounds_dir", os.path.join(os.path.dirname(HERE), "sounds")),
                                  ("volume_pct", 35), ("tail_s", 1.5), ("beep_moves", True),
                                  ("reconnect_s", 20.0)):
                self.declare_parameter(name, default)
            p = lambda n: self.get_parameter(n).value  # noqa: E731
            self.mac, self.dir = p("mac"), p("sounds_dir")
            self.volume, self.tail = int(p("volume_pct")), float(p("tail_s"))
            self.beep_moves, self.reconnect_s = bool(p("beep_moves")), float(p("reconnect_s"))
            self.sink = "bluez_sink.%s.a2dp_sink" % self.mac.replace(":", "_")
            self.env = dict(os.environ)
            self.env.setdefault("XDG_RUNTIME_DIR", "/run/user/%d" % os.getuid())
            self.clips = ({f[:-4] for f in os.listdir(self.dir) if f.endswith(".wav")}
                          if os.path.isdir(self.dir) else set())
            if not self.clips:
                self.get_logger().error("no clips in %s: run scripts/make_speech.py on the "
                                        "laptop and copy sounds/ to the board" % self.dir)
            self.q, self.cv = collections.deque(), threading.Condition()
            self.proc, self.running, self.cut = None, True, False
            self.connected, self.talking, self.talk_until = False, None, 0.0
            self.last_said, self.last_clip, self.warned = {}, None, set()
            self.estop, self.err, self.t_alarm = None, None, -1e9
            self.pub_talk = self.create_publisher(Bool, "/speaker/talking", latched)
            self.pub_status = self.create_publisher(String, "/speaker/status", 10)
            self.set_talking(False)
            self.create_subscription(String, "/pick_run/event", self.on_event, 10)
            self.create_subscription(String, "/fr5/state", self.on_arm, 10)
            self.create_subscription(String, "/speaker/say", self.on_say, 10)
            self.create_timer(1.0, self.publish_status)
            threading.Thread(target=self.player, daemon=True).start()
            threading.Thread(target=self.monitor, daemon=True).start()
            self.get_logger().info("speaker %s (%s), %d clips in %s" % (
                self.mac, self.sink, len(self.clips), self.dir))

        # ---- inputs ----
        def on_event(self, msg):
            try:
                ev = json.loads(msg.data)
            except ValueError:
                return
            names, urgent = clips_for(ev, self.beep_moves)
            if ev.get("event") == "halted" and time.monotonic() - self.t_alarm < 5.0:
                return                      # "Emergency button pressed." / "Arm error." said
            self.enqueue(names, urgent)

        def on_arm(self, msg):
            try:
                a = json.loads(msg.data)
            except ValueError:
                return
            estop = bool(a.get("emergency_stop"))
            err = a.get("error") not in (None, [0, 0])
            if estop and self.estop is False:
                self.t_alarm = time.monotonic()
                self.enqueue(["estop"], True)
            elif err and self.err is False and not estop:
                self.t_alarm = time.monotonic()
                self.enqueue(["arm_error"], True)
            self.estop, self.err = estop, err

        def on_say(self, msg):
            self.enqueue(msg.data.replace(",", " ").split())

        # ---- queue and playback ----
        def enqueue(self, names, urgent=False):
            for n in names:
                if n not in self.clips and n not in self.warned:
                    self.warned.add(n)
                    self.get_logger().warning("no clip %s.wav in %s" % (n, self.dir))
            names = [n for n in names if n in self.clips]
            if not names:
                return
            key, now = tuple(names), time.monotonic()
            if key != ("beep",) and now - self.last_said.get(key, -1e9) < 3.0:
                return                      # the same thing twice in a row
            self.last_said[key] = now
            with self.cv:
                if urgent:
                    self.q.clear()
                    self.cut = True             # the player drops the rest of its item
                    if self.proc and self.proc.poll() is None:
                        self.proc.kill()        # cut off what is playing (paplay exits 0
                    self.q.append(names)        # on SIGTERM, after draining)
                elif names == ["beep"] and (self.q or self.proc):
                    return                  # a beep only when nothing else is said
                else:
                    if len(self.q) >= 4:
                        self.q.popleft()    # keep up: drop the oldest
                    self.q.append(names)
                self.cv.notify()

        def set_talking(self, on):
            if on != self.talking:
                self.talking = on
                self.pub_talk.publish(Bool(data=on))

        def player(self):
            while self.running:
                with self.cv:
                    if not self.q:
                        if self.talking and time.monotonic() >= self.talk_until:
                            self.set_talking(False)
                        self.cv.wait(0.1)
                        continue
                    names = self.q.popleft()
                    self.cut = False
                if not self.connected:
                    self.get_logger().info("not said (speaker missing): %s" % " ".join(names))
                    continue                # nobody would hear it
                self.set_talking(True)
                for n in names:
                    ok = self.play(n)
                    self.get_logger().info("said %s%s" % (n, "" if ok else " (cut off or failed)"))
                    if not ok:
                        break
                self.talk_until = time.monotonic() + self.tail

        def play(self, name):
            path = os.path.join(self.dir, name + ".wav")
            try:
                with self.cv:
                    self.proc = subprocess.Popen(["paplay", "-d", self.sink, path], env=self.env,
                                                 stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
                proc = self.proc
                try:
                    _, err = proc.communicate(timeout=20)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.communicate()
                    err = b"timeout"
                self.last_clip = name
                if self.cut:
                    return False
                if proc.returncode != 0:
                    self.get_logger().warning("paplay %s: %s" % (
                        name, err.decode(errors="replace").strip() or proc.returncode))
                return proc.returncode == 0
            finally:
                with self.cv:
                    self.proc = None

        # ---- connection ----
        def run(self, cmd, timeout=5.0):
            try:
                return subprocess.run(cmd, env=self.env, capture_output=True, text=True,
                                      timeout=timeout)
            except (OSError, subprocess.TimeoutExpired) as e:
                self.get_logger().warning("%s: %s" % (cmd[0], e))
                return None

        def monitor(self):
            last_try = -1e9
            while self.running:
                r = self.run(["pactl", "list", "short", "sinks"])
                ok = bool(r and r.returncode == 0 and self.sink in r.stdout)
                if ok and not self.connected:
                    self.run(["pactl", "set-sink-volume", self.sink, "%d%%" % self.volume])
                    self.connected = True
                    self.get_logger().info("speaker connected, volume %d %%" % self.volume)
                    self.enqueue(["speaker_ready"])
                elif not ok and self.connected:
                    self.connected = False
                    self.get_logger().warning("speaker missing: reconnecting every %.0f s"
                                              % self.reconnect_s)
                if not ok and time.monotonic() - last_try >= self.reconnect_s:
                    last_try = time.monotonic()
                    self.run(["bluetoothctl", "connect", self.mac], timeout=15.0)
                time.sleep(2.0)

        def publish_status(self):
            self.pub_status.publish(String(data=json.dumps({
                "connected": self.connected, "mac": self.mac, "sink": self.sink,
                "talking": bool(self.talking), "queue": len(self.q),
                "last_clip": self.last_clip})))

        def close(self):
            self.running = False
            with self.cv:
                if self.proc and self.proc.poll() is None:
                    self.proc.terminate()
            self.set_talking(False)

    return rclpy, Speaker


def main():
    import sys
    if "--test" in sys.argv:
        raise SystemExit(0 if _self_test() else 1)
    rclpy, Speaker = make_node()
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    rclpy.init()
    node = Speaker()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
