#!/usr/bin/env python3
"""Speech clips for the robot's speaker (ros/speaker_node.py), made on the laptop.

Renders every phrase of config/speech.json with Piper (offline neural speech)
and two tones (beep, chime) into sounds/<name>.wav, mono 16-bit, each with
lead_s of silence in front: a Bluetooth speaker wakes from idle with a short
gap that would otherwise cut off the first syllable.

The board has no internet and no speech engine, so the clips are made here and
copied over. sounds/ is not in git: the voice's training data has its own
licence (see the voice's MODEL_CARD on huggingface.co/rhasspy/piper-voices).

    D=../rdk-x5-dreamkeeper-data
    python3 -m venv $D/tts_venv && $D/tts_venv/bin/pip install piper-tts
    $D/tts_venv/bin/python -m piper.download_voices en_US-lessac-medium \\
        --data-dir $D/piper_voices
    $D/tts_venv/bin/python scripts/make_speech.py --voices $D/piper_voices
    scp sounds/*.wav sunrise@<board>:~/dreamkeeper/sounds/
"""
import argparse
import io
import json
import math
import os
import struct
import warnings
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
TONES = {                      # name: [(frequency Hz, seconds)], amplitude 0.25
    "beep": [(1000.0, 0.12)],                 # an arm move starts
    "chime": [(660.0, 0.12), (880.0, 0.20)],  # an object is in its bin
}


def tone(parts, rate, amp=0.25):
    """int16 samples of the tones in parts, with 5 ms fades against clicks."""
    out = bytearray()
    fade = int(rate * 0.005)
    for freq, sec in parts:
        n = int(rate * sec)
        for i in range(n):
            g = min(1.0, i / fade, (n - 1 - i) / fade)
            out += struct.pack("<h", int(32767 * amp * g * math.sin(2 * math.pi * freq * i / rate)))
    return bytes(out)


def write(path, pcm, rate, lead_s, tail_s=0.1):
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(b"\0\0" * int(rate * lead_s) + pcm + b"\0\0" * int(rate * tail_s))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--config", default=os.path.join(REPO, "config", "speech.json"))
    ap.add_argument("--voices", required=True, help="folder with the Piper voice (.onnx + .json)")
    ap.add_argument("--out", default=os.path.join(REPO, "sounds"))
    args = ap.parse_args()
    with open(args.config) as f:
        cfg = json.load(f)
    os.makedirs(args.out, exist_ok=True)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", DeprecationWarning)
        from piper import PiperVoice
    voice = PiperVoice.load(os.path.join(args.voices, cfg["voice"] + ".onnx"))
    lead = float(cfg.get("lead_s", 0.35))
    rate = None
    for name, text in cfg["clips"].items():
        buf = io.BytesIO()
        with wave.open(buf, "wb") as w:
            voice.synthesize_wav(text, w)
        buf.seek(0)
        with wave.open(buf) as r:
            if r.getnchannels() != 1 or r.getsampwidth() != 2:
                raise SystemExit("%s: expected mono 16-bit from Piper" % name)
            rate = r.getframerate()
            pcm = r.readframes(r.getnframes())
        write(os.path.join(args.out, name + ".wav"), pcm, rate, lead)
        print("%-15s %4.1f s  %s" % (name, len(pcm) / 2 / rate + lead + 0.1, text))
    for name, parts in TONES.items():
        write(os.path.join(args.out, name + ".wav"), tone(parts, rate), rate, lead)
        print("%-15s tone %s" % (name, parts))
    print("%d clips in %s" % (len(cfg["clips"]) + len(TONES), args.out))


if __name__ == "__main__":
    main()
