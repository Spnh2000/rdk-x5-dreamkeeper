#!/usr/bin/env python3
"""Teach a pose for the arm bridge: home, or the release pose over a bin.
READS ONLY: the operator moves the arm with the pendant; nothing here sends
anything to the arm.

The operator jogs the arm to the pose, flange pointing down, and lets it rest.
At the next rest the flange pose (mean of 1 s from /fr5/state) is written to
the workcell file:
  home     the view the sorter starts from (all objects in view)
  bin_A .. bin_D
           fingertips over the bin where the object is let go (the bridge
           comes in at carry height and goes straight down to this pose);
           tilted up to 15 deg, it is stored pointing straight down above
           the fingertips (home and views: within 5 deg of straight down)
  view_2, view_3
           more views the sorting loop looks from when nothing pickable is
           left in the home view (e.g. over the part of the table at the edge
           of the home view)

    source /opt/tros/humble/setup.bash
    python3 teach_pose.py bin_A        # while sorter.launch.py runs (arm state)
    python3 teach_pose.py home --show  # print the workcell file
"""
import argparse
import datetime
import json
import math
import os
import re
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
NAMES = ("home", "bin_A", "bin_B", "bin_C", "bin_D", "view_2", "view_3")


def dump(cell):
    """JSON with 2-space indent, number lists on one line."""
    text = json.dumps(cell, indent=2)
    return re.sub(r"\[\s+([-0-9., \n]*?)\s+\]",
                  lambda m: "[" + ", ".join(x.strip() for x in m.group(1).split(",")) + "]",
                  text) + "\n"


def circ_mean(deg):
    s = sum(math.sin(math.radians(a)) for a in deg)
    c = sum(math.cos(math.radians(a)) for a in deg)
    return math.degrees(math.atan2(s, c))


class Teach(Node):
    def __init__(self, args):
        super().__init__("teach_pose")
        self.args, self.samples, self.done = args, [], False
        self.start = time.monotonic()
        self.create_subscription(String, "/fr5/state", self.on_arm, 10)
        print("waiting for the arm to rest (jog it to the %s pose, flange pointing down) ..."
              % args.name, flush=True)

    def on_arm(self, msg):
        a = json.loads(msg.data)
        if not (a.get("fresh") and a.get("still")):
            self.samples = []
            return
        self.samples.append(a["flange_pose"])
        if len(self.samples) < 20:
            return
        s = self.samples
        pose = [sum(p[i] for p in s) / len(s) for i in range(3)] + [
            circ_mean([p[i] for p in s]) for i in range(3, 6)]
        self.save(pose, a)
        self.done = True

    def save(self, pose, a):
        args = self.args
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, math.cos(math.radians(pose[3]))
                                                     * math.cos(math.radians(pose[4]))))))
        tips = pose[2] - args.tcp - args.table_z
        print("flange pose (mean of 1 s): %s" % ", ".join("%.1f" % v for v in pose))
        print("tilt from pointing down %.1f deg; fingertips about %.0f mm above the table "
              "(tool %d, error %s)" % (180.0 - tilt if tilt > 90 else tilt, tips, a["tool"],
                                       a["error"]))
        # the controller reports the flange in the ACTIVE work object's frame
        # (2026-12-17: work object 19, offset x -450 z -5, gave a bin 450 mm off; the
        # FR5 model from the joints showed it); the bridge and pick_run use the base
        off = a.get("wobj_offset")
        if off is None or any(abs(v) > 1e-3 for v in off):
            print("NOT SAVED: work object %s is active with offset %s, so this pose is not in "
                  "the base frame. Select a work object with zero offset (e.g. 1) on the "
                  "pendant, then teach again." % (a.get("wobj"), off))
            return
        if args.name.startswith("bin_"):
            # the bridge releases with the flange straight down above the bin's flange
            # position, so what counts is where the fingertips are: store the straight-down
            # pose above them (2026-12-17: a bin taught 6 deg tilted, fingertips 14 mm
            # from below the flange). Euler: R = Rz(rz) Ry(ry) Rx(rx), as the controller
            # (checked against the FR5 model from the joints).
            down = 180.0 - tilt if tilt > 90 else tilt
            if down > 15.0:
                print("NOT SAVED: the flange is %.1f deg from pointing down (at most 15)" % down)
                return
            rx, ry, rz = (math.radians(v) for v in pose[3:6])
            axis = (math.cos(rz) * math.sin(ry) * math.cos(rx) + math.sin(rz) * math.sin(rx),
                    math.sin(rz) * math.sin(ry) * math.cos(rx) - math.cos(rz) * math.sin(rx),
                    math.cos(ry) * math.cos(rx))
            tip = [p + args.tcp * u for p, u in zip(pose[:3], axis)]
            if down > 0.5:
                print("fingertips at %s; stored pointing straight down above them "
                      "(%.1f mm from below the tilted flange)"
                      % (", ".join("%.1f" % v for v in tip),
                         math.hypot(tip[0] - pose[0], tip[1] - pose[1])))
            pose = [tip[0], tip[1], tip[2] + args.tcp, 180.0, 0.0, pose[5]]
        elif abs(abs(pose[3]) - 180.0) > 5.0 or abs(pose[4]) > 5.0:
            print("NOT SAVED: the flange should point straight down (rx 180, ry 0 within 5 deg)")
            return
        cell = {}
        if os.path.exists(args.workcell):
            with open(args.workcell) as f:
                cell = json.load(f)
        if args.name.startswith("view_"):
            # a view must show something new: not (nearly) home or another view
            # (2026-12-14: a "view 2" was recorded with the arm still at home)
            others = [("home", (cell.get("home") or {}).get("flange"))] + [
                ("view_" + k, (v or {}).get("flange")) for k, v in (cell.get("views") or {}).items()
                if "view_" + k != args.name]
            for n, f in others:
                if f and math.dist(f[:3], pose[:3]) < 20.0:
                    print("NOT SAVED: this is %.0f mm from %s; jog the arm to the new view first"
                          % (math.dist(f[:3], pose[:3]), n))
                    return
        today = datetime.date.today()
        entry = {"flange": [round(v, 1) for v in pose],
                 # the board has no clock sync: no date when its clock is clearly wrong
                 "taught": today.isoformat() if today.year >= 2025 else args.date}
        if args.name == "home":
            cell["home"] = entry
        elif args.name.startswith("view_"):
            cell.setdefault("views", {})[args.name[-1]] = entry
        else:
            cell.setdefault("bins", {})[args.name[-1]] = entry
        with open(args.workcell, "w") as f:
            f.write(dump(cell))
        print("saved %s in %s" % (args.name, args.workcell))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("name", choices=NAMES)
    ap.add_argument("--workcell", default=os.path.join(os.path.dirname(HERE), "config",
                                                       "workcell.json"))
    ap.add_argument("--tcp", type=float, default=128.6, help="flange face to fingertips, mm")
    ap.add_argument("--table-z", type=float, default=-5.7)
    ap.add_argument("--timeout", type=float, default=300.0)
    ap.add_argument("--date", help="date to store when the board's clock is wrong (YYYY-MM-DD)")
    ap.add_argument("--show", action="store_true", help="print the workcell file and exit")
    args = ap.parse_args()
    if args.show:
        with open(args.workcell) as f:
            print(f.read())
        return 0
    rclpy.init()
    node = Teach(args)
    try:
        while rclpy.ok() and not node.done and time.monotonic() - node.start < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not node.done:
        print("no rest within %.0f s" % args.timeout)
    return 0 if node.done else 1


if __name__ == "__main__":
    sys.exit(main())
