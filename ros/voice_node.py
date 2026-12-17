#!/usr/bin/env python3
"""Voice commands for the sorter: USB microphone -> /voice/command.

Speech recognition runs here, on the board's CPU, offline: Vosk (Kaldi) with
the small English model and a grammar that holds only the command words of
config/voice.json (plus "[unk]" for everything else). A closed word list is far
more reliable for single spoken words than free speech-to-text: SenseVoice
heard "banana" as "no no" and "stop" as "up" in our test.

Audio:  arecord -D <mic> (16 kHz mono S16), read in 0.1 s chunks.
Out:    /voice/command  std_msgs/String JSON {"cmd": "start" | "stop" | "sort",
                        "classes": [...], "word": "...", "text": "..."}
        /voice/heard    std_msgs/String, every recognised phrase (for the log)

"stop" acts on the partial result (as soon as the word is heard, without
waiting for the end of the phrase); the other words act on the final result
only when the command word is the whole phrase and its
confidence reaches min_conf (stray sounds come out as "[unk]" or as a word
with a low confidence). The same command again within
repeat_ignore_s is ignored. Nothing here moves the arm: scripts/pick_run.py
--voice acts on the commands.

While the robot's own speaker talks (/speaker/talking from ros/speaker_node.py,
at most max_talk_s 20 s, in case the speaker node dies mid-sentence), every
command but "stop" is ignored: the microphone hears the speaker too, and
"Okay. Sorting the cups." must not become a command.

Parameters: config (../config/voice.json), mic (plughw:CARD=Device,DEV=0),
model (~/models/vosk-model-small-en-us-0.15), min_conf (0.8),
engine ("vosk", or "topic": take text from asr_topic, e.g. SenseVoice's).
"""
import json
import os
import re
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

HERE = os.path.dirname(os.path.abspath(__file__))
RATE = 16000
CHUNK = RATE // 10 * 2                 # 0.1 s of 16-bit mono


def parse(text, words):
    """The command in a recognised text, or None."""
    toks = re.findall(r"[a-z]+", text.lower())
    hits = [(t, words[t]) for t in toks if t in words]
    if not hits:
        return None
    for t, c in hits:                  # stop first: safety over everything else
        if c["cmd"] == "stop":
            return t, c
    return hits[0]


def accepted(result, min_conf, words):
    """The text of a Vosk final result to act on, or "".

    "stop" counts whatever else was heard and however sure (stopping is always
    safe). Any other command must be the only word of the phrase and reach
    min_conf: "start" once came out as "[unk] ruler ruler" (0.68)."""
    ws = [w for w in result.get("result", []) if w["word"] != "[unk]"]
    if any(words.get(w["word"], {}).get("cmd") == "stop" for w in ws):
        return "stop"
    if len(result.get("result", [])) == 1 and len(ws) == 1 and ws[0].get("conf", 1.0) >= min_conf:
        return ws[0]["word"]
    return ""


class Voice(Node):
    def __init__(self):
        super().__init__("voice")
        self.declare_parameter("config", os.path.join(os.path.dirname(HERE), "config",
                                                      "voice.json"))
        self.declare_parameter("engine", "vosk")
        self.declare_parameter("mic", "plughw:CARD=Device,DEV=0")
        self.declare_parameter("model", os.path.expanduser(
            "~/models/vosk-model-small-en-us-0.15"))
        self.declare_parameter("min_conf", 0.8)
        self.declare_parameter("asr_topic", "/audio_asr")
        with open(self.get_parameter("config").value) as f:
            self.cfg = json.load(f)
        self.words = {k.lower(): v for k, v in self.cfg["words"].items()}
        self.last = (None, 0.0)
        self.lock = threading.Lock()
        self.running = False
        self.proc = None
        self.pub = self.create_publisher(String, "/voice/command", 10)
        self.heard = self.create_publisher(String, "/voice/heard", 10)
        self.talking_since = None          # the robot's speaker is talking (monotonic s)
        self.create_subscription(
            Bool, "/speaker/talking", self.on_talking,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.get_logger().info("listening for: %s" % ", ".join(sorted(self.words)))
        if self.get_parameter("engine").value == "topic":
            self.create_subscription(String, self.get_parameter("asr_topic").value,
                                     lambda m: self.on_text(m.data.strip()), 10)
        else:
            self.running = True
            threading.Thread(target=self.listen, daemon=True).start()

    # ---- Vosk ----
    def listen(self):
        import vosk
        vosk.SetLogLevel(-1)
        model = vosk.Model(self.get_parameter("model").value)
        grammar = sorted(self.words) + ["[unk]"]
        mic = self.get_parameter("mic").value
        min_conf = self.get_parameter("min_conf").value
        while self.running:
            rec = vosk.KaldiRecognizer(model, RATE, json.dumps(grammar))
            rec.SetWords(True)
            self.proc = subprocess.Popen(
                ["arecord", "-q", "-D", mic, "-f", "S16_LE", "-r", str(RATE), "-c", "1",
                 "-t", "raw"], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self.get_logger().info("microphone %s open" % mic)
            stopped = False            # "stop" already acted on from the partial result
            while self.running:
                data = self.proc.stdout.read(CHUNK)
                if not data:
                    break
                if rec.AcceptWaveform(data):
                    res = json.loads(rec.Result())
                    if res.get("text"):
                        self.heard.publish(String(data=res["text"]))
                        self.get_logger().info("heard %r (%s)" % (res["text"], ", ".join(
                            "%s %.2f" % (w["word"], w.get("conf", 1))
                            for w in res.get("result", []))))
                    text = accepted(res, min_conf, self.words)
                    if text and not stopped:
                        self.on_text(text)
                    stopped = False
                else:
                    part = json.loads(rec.PartialResult()).get("partial", "")
                    hit = parse(part, self.words) if part else None
                    if hit and hit[1]["cmd"] == "stop" and not stopped:
                        stopped = True
                        self.on_text(part)
            err = self.proc.stderr.read().decode(errors="replace").strip()
            self.proc.wait()
            if self.running:
                self.get_logger().error("microphone %s closed (%s); retrying in 2 s"
                                        % (mic, err or "rc %s" % self.proc.returncode))
                time.sleep(2.0)

    def close(self):
        self.running = False
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()

    def on_talking(self, msg):
        self.talking_since = time.monotonic() if msg.data else None

    def speaker_talking(self, max_talk_s=20.0):
        t = self.talking_since
        return t is not None and time.monotonic() - t < max_talk_s

    # ---- text -> command ----
    def on_text(self, text):
        hit = parse(text, self.words)
        if hit is None:
            return
        word, c = hit
        if c["cmd"] != "stop" and self.speaker_talking():
            self.get_logger().info("ignored %r: the robot's own speaker is talking" % text)
            return
        cmd = {"cmd": c["cmd"], "classes": c.get("classes") or (
            self.cfg["all_classes"] if c["cmd"] == "start" else []), "word": word, "text": text}
        key = (cmd["cmd"], tuple(cmd["classes"]))
        now = time.monotonic()
        with self.lock:
            if key == self.last[0] and now - self.last[1] < self.cfg.get("repeat_ignore_s", 2.0):
                return
            self.last = (key, now)
        self.pub.publish(String(data=json.dumps(cmd)))
        self.get_logger().info("command: %s %s (%r)" % (cmd["cmd"], cmd["classes"], text))


def _self_test():
    words = {"start": {"cmd": "start"}, "stop": {"cmd": "stop"},
             "banana": {"cmd": "sort", "classes": ["banana"]}}
    cases = [("Banana.", "banana"), ("start please", "start"), ("STOP!", "stop"),
             ("banana, no, stop", "stop"), ("hello there", None), ("the bananas", None)]
    ok = True
    for text, want in cases:
        got = parse(text, words)
        got = got[0] if got else None
        ok &= got == want
        print("%-22r -> %-8s %s" % (text, got, "ok" if got == want else "FAIL"))
    W = lambda *ws: {"result": [{"word": w, "conf": c} for w, c in ws]}
    for res, want in [(W(("banana", 1.0)), "banana"), (W(("start", 0.7)), ""),
                      (W(("[unk]", 1.0), ("ruler", 0.68), ("ruler", 0.68)), ""),
                      (W(("banana", 1.0), ("cup", 1.0)), ""), (W(("[unk]", 1.0)), ""),
                      (W(("[unk]", 1.0), ("stop", 0.4)), "stop")]:
        got = accepted(res, 0.8, words)
        ok &= got == want
        print("%-60s -> %-8r %s" % ([(w["word"], w["conf"]) for w in res["result"]], got,
                                     "ok" if got == want else "FAIL"))
    print("self-test", "passed" if ok else "FAILED")
    return ok


def main():
    import sys
    if "--test" in sys.argv:
        raise SystemExit(0 if _self_test() else 1)
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    rclpy.init()
    node = Voice()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
