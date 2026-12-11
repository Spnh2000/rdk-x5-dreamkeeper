#!/usr/bin/env python3
"""Check that the sorter's object positions agree when seen from different arm poses.

Subscribes to /sorter/status (sorter_node). Each time the arm has stood still
at a new pose (at least --min-move mm or --min-turn deg from the poses already
recorded) for --settle seconds, the stable objects that have a position and
are not cut by the image border are recorded. At the end (--poses reached, --timeout, or Ctrl+C) the objects are
matched across poses by class and base position (within --match mm), and for
each object the spread of its position, width and length is printed.

The pose the arm is in at start is not recorded (unless --record-start): the
objects can be arranged there. After that the objects must stay where they
are; only the arm moves. Nothing is sent to
the arm: the operator moves it.

    source /opt/tros/humble/setup.bash
    python3 check_positions.py --poses 4      # while sorter.launch.py runs
"""
import argparse
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def pose_delta(a, b):
    dt = math.dist(a[:3], b[:3])
    dr = max(abs((x - y + 180.0) % 360.0 - 180.0) for x, y in zip(a[3:], b[3:]))
    return dt, dr


class Recorder(Node):
    def __init__(self, args):
        super().__init__("check_positions")
        self.args = args
        self.poses, self.records = [], []        # records: (pose index, object dict)
        self.candidate, self.since = None, None
        self.skip = None if args.record_start else "first"     # pose at start: not recorded
        self.create_subscription(String, "/sorter/status", self.on_status, 10)

    def on_status(self, msg):
        s = json.loads(msg.data)
        arm = s.get("arm")
        now = time.monotonic()
        if not arm or not arm["fresh"] or not arm["still"] or arm["error"] != [0, 0]:
            self.candidate = None
            return
        pose = arm["flange_pose"]
        if self.skip == "first":
            self.skip = pose
            print("not recording the start pose: arrange the objects, then move the arm",
                  flush=True)
        if self.skip is not None and all(a < b for a, b in zip(
                pose_delta(pose, self.skip), (self.args.min_move, self.args.min_turn))):
            return
        if any(d[0] < self.args.min_move and d[1] < self.args.min_turn
               for d in (pose_delta(pose, p) for p in self.poses)):
            return                                  # already recorded here
        d = None if self.candidate is None else pose_delta(pose, self.candidate)
        if d is None or d[0] > 0.5 or d[1] > 0.2:
            self.candidate, self.since = pose, now
            return
        if now - self.since < self.args.settle:
            return
        # objects cut by the image border are left out: part of them is not seen,
        # so their centre moves with the view (the sorter does not pick them either)
        objs = [o for o in s["objects"] if o["stable"] and o["base_mm"]
                and "at image border" not in o["why_not"]]
        self.poses.append(pose)
        k = len(self.poses) - 1
        for o in objs:
            self.records.append((k, o))
        print("pose %d (flange %s): %s" % (k + 1, ", ".join("%.1f" % v for v in pose), "".join(
            "\n  %-10s at (%.1f, %.1f) w %.1f, top z %.0f, Y %d, %s" % (
                o["class"], o["base_mm"]["x"], o["base_mm"]["y"], o["base_mm"]["width"],
                o["base_mm"]["z_top"], o["brightness"],
                "graspable" if o["graspable"] else "not graspable: " + ", ".join(o["why_not"]))
            for o in objs) or "no objects"), flush=True)
        self.candidate = None


def report(poses, records, match):
    clusters = []                       # [class, [(pose, obj), ...]]
    for k, o in records:
        b = o["base_mm"]
        best = None
        for c in clusters:
            if c[0] != o["class"] or any(kk == k for kk, _ in c[1]):
                continue
            mx = np.mean([[q["base_mm"]["x"], q["base_mm"]["y"]] for _, q in c[1]], axis=0)
            d = math.hypot(b["x"] - mx[0], b["y"] - mx[1])
            if d < match and (best is None or d < best[0]):
                best = (d, c)
        if best:
            best[1][1].append((k, o))
        else:
            clusters.append([o["class"], [(k, o)]])
    print("\n%d poses. Per object (seen from at least 2 poses):" % len(poses))
    print("%-11s %5s %18s %12s %16s %16s %10s %10s" % (
        "object", "poses", "mean x, y (mm)", "spread (mm)", "width (mm)", "length (mm)",
        "Y", "graspable"))
    spreads = []
    for cls, obs in clusters:
        if len(obs) < 2:
            continue
        xy = np.array([[q["base_mm"]["x"], q["base_mm"]["y"]] for _, q in obs])
        m = xy.mean(0)
        spread = np.linalg.norm(xy - m, axis=1).max()
        spreads.append(spread)
        w = [q["base_mm"]["width"] for _, q in obs]
        ln = [q["base_mm"]["length"] for _, q in obs]
        extra = ""
        if cls == "cup":
            r = [q["base_mm"].get("body_r", 0) for _, q in obs]
            extra = "  body r %.1f-%.1f" % (min(r), max(r))
        y = [q["brightness"] for _, q in obs]
        g = sum(q["graspable"] for _, q in obs)
        print("%-11s %5d %8.1f, %8.1f %12.1f %7.1f - %6.1f %7.1f - %6.1f %4d - %3d %6d/%d%s" % (
            cls, len(obs), m[0], m[1], spread, min(w), max(w), min(ln), max(ln),
            min(y), max(y), g, len(obs), extra))
    if spreads:
        print("largest position spread: %.1f mm (distance of a single pose from the object's mean)"
              % max(spreads))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--poses", type=int, default=4)
    ap.add_argument("--timeout", type=float, default=900.0)
    ap.add_argument("--settle", type=float, default=2.0, help="seconds still before recording")
    ap.add_argument("--min-move", type=float, default=20.0)
    ap.add_argument("--min-turn", type=float, default=5.0)
    ap.add_argument("--match", type=float, default=40.0, help="mm, same object across poses")
    ap.add_argument("--record-start", action="store_true",
                    help="also record the pose the arm is in at start (default: arrange the "
                    "objects there, recording starts at the next pose)")
    args = ap.parse_args()
    rclpy.init()
    node = Recorder(args)
    t_end = time.monotonic() + args.timeout
    print("Move the arm to %d poses, objects in view; each pose is recorded after %.0f s still."
          % (args.poses, args.settle), flush=True)
    try:
        while rclpy.ok() and len(node.poses) < args.poses and time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        report(node.poses, node.records, args.match)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
