#!/usr/bin/env python3
"""Check a grasp plan against the real gripper. READS ONLY: the operator moves
the arm with the pendant; nothing here sends anything to the arm.

1. While the arm rests with the object in view, the sorter's grasp plan for
   the object (--cls) is stored (mean of 10 plans).
2. The operator lowers the OPEN fingers around the object with the pendant,
   centred and closing across it as if to grip it, fingertips at about the
   planned height, touching nothing; then holds still.
3. At the first rest at least --min-drop mm below the start, the flange pose
   (mean over 1 s) is compared with the plan:
   - fingertip position: flange + R * (0, 0, tcp) against the planned point;
   - jaw direction: the flange's jaw axis (--jaw-flange-deg in the flange
     frame) in the base frame, against the planned jaw direction (mod 180);
     the difference is the error of --jaw-flange-deg if the fingers were
     lined up by eye;
   - tilt of the gripper axis from vertical.
   With --rests 2, centred on the same object both times and the wrist turned
   half a turn in between: the gripper centre's offset from the flange axis
   along the jaws.
   With --tip-height (the fingertips' height above the table, measured with a
   ruler at the rest): the flange-to-fingertip length that fits it,
   (flange z - table z - height) / cos(tilt). Done 2026-12-11: 22 mm -> 128.6.

    source /opt/tros/humble/setup.bash
    python3 check_grasp.py --cls ruler       # while sorter.launch.py runs
    python3 check_grasp.py --plan=-357.6,192.8,11.3,63.4   # plan given (x, y, z,
        # jaw deg), e.g. from the sorter's log: compared at the next rest after a move
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera_model import T_pose  # noqa: E402


def wrap180(a):
    return (a + 90.0) % 180.0 - 90.0


class Check(Node):
    def __init__(self, args):
        super().__init__("check_grasp")
        self.args = args
        self.plans, self.ref = [], None
        self.start_z, self.samples = None, []
        self.prior = [[float(v) for v in args.prior.split(",")]] if args.prior else []
        self.rests, self.last = list(self.prior), (self.prior[-1] if self.prior else None)
        self.result = None
        if args.plan:
            x, y, z, jaw = (float(v) for v in args.plan.split(","))
            self.ref = {"x": x, "y": y, "z": z, "jaw_deg": jaw % 180.0}
            args.min_drop = -1e9
            print("plan given: fingertips at x %.1f y %.1f z %.1f, jaws at %.1f deg; compared "
                  "at the next rest after a move" % (x, y, z, jaw), flush=True)
        self.create_subscription(String, "/sorter/status", self.on_status, 10)
        self.create_subscription(String, "/fr5/state", self.on_arm, 50)

    def on_status(self, msg):
        if self.ref is not None:
            return
        s = json.loads(msg.data)
        arm = s.get("arm")
        if not arm or not arm["still"] or arm["error"] != [0, 0]:
            return
        objs = [o for o in s["objects"] if o["class"] == self.args.cls and o.get("grasp")]
        if len(objs) != 1:
            if len(objs) > 1:
                print("%d %s with a plan in view: leave only one" % (len(objs), self.args.cls),
                      flush=True)
            return
        self.plans.append((objs[0]["grasp"], objs[0]["base_mm"], arm["flange_pose"]))
        if len(self.plans) >= 10:
            g = [p[0] for p in self.plans]
            jaw = np.degrees(np.angle(np.mean([np.exp(2j * math.radians(x["jaw_deg"]))
                                               for x in g]))) / 2 % 180.0
            self.ref = {"x": np.mean([x["x"] for x in g]), "y": np.mean([x["y"] for x in g]),
                        "z": np.mean([x["z"] for x in g]), "jaw_deg": jaw,
                        "rz_deg": g[-1]["rz_deg"], "rule": g[-1]["rule"],
                        "base": self.plans[-1][1], "start": self.plans[-1][2]}
            r = self.ref
            print("plan for the %s (mean of 10): fingertips at x %.1f y %.1f z %.1f mm, jaws at "
                  "%.1f deg, flange rz %.1f or %.1f\n  object: %.1f x %.1f mm, long side at "
                  "%.1f deg, top z %.1f\nNow lower the OPEN fingers around it with the pendant "
                  "(slowly), centred and across it, fingertips at about z %.0f (%.0f mm above "
                  "the table), touching nothing; then hold still." % (
                      self.args.cls, r["x"], r["y"], r["z"], r["jaw_deg"], r["rz_deg"],
                      (r["rz_deg"] + 180.0) % 360.0 - 180.0, r["base"]["length"],
                      r["base"]["width"], r["base"]["yaw_deg"], r["base"]["z_top"], r["z"],
                      r["z"] - self.args.table_z), flush=True)

    def on_arm(self, msg):
        if self.ref is None or self.result is not None:
            return
        a = json.loads(msg.data)
        if not a["fresh"]:
            return
        pose = a["flange_pose"]
        if self.start_z is None:
            self.start_z = pose[2]
            if self.last is None:
                self.last = pose
        if not a["still"]:
            self.samples = []
            return
        # a new rest: away from the last one (or the start), not a "still" blip in place
        dt = math.dist(pose[:3], self.last[:3])
        dr = max(abs((x - y + 180.0) % 360.0 - 180.0) for x, y in zip(pose[3:], self.last[3:]))
        if (dt < 1.0 and dr < 0.5) or pose[2] > self.start_z - self.args.min_drop:
            self.samples = []
            return
        if self.args.half_turn and self.prior and (
                abs((pose[5] - self.prior[0][5] + 180.0) % 360.0 - 180.0) < 150.0
                or abs(pose[2] - self.prior[0][2]) > 15.0):
            self.samples = []                    # not yet turned and back down: keep waiting
            return
        if a["error"] != [0, 0]:
            print("arm error %s: clear it on the pendant" % a["error"], flush=True)
            self.samples = []
            return
        self.samples.append(pose)
        if len(self.samples) >= 20:                      # 1 s at 20 Hz
            pose = np.mean(self.samples, axis=0).tolist()
            self.rests.append(pose)
            self.last = pose
            print("--- rest %d of %d" % (len(self.rests), self.args.rests + len(self.prior)),
                  flush=True)
            lines = self.report(pose)
            if len(self.rests) < self.args.rests + len(self.prior):
                self.samples = []
                print("move to the next pose and hold still", flush=True)
            else:
                self.result = lines + self.half_turn()

    def half_turn(self):
        """Rests centred on the same object with the wrist turned by half a turn
        give the gripper centre's offset from the flange axis along the jaws:
        the plan's error and where the object lies drop out."""
        r, args, out = self.ref, self.args, []
        u = np.array([math.cos(math.radians(r["jaw_deg"])), math.sin(math.radians(r["jaw_deg"]))])
        a = math.radians(args.jaw_flange_deg)
        for i in range(len(self.rests)):
            for j in range(i + 1, len(self.rests)):
                A, B = T_pose(self.rests[i]), T_pose(self.rests[j])
                turn = (self.rests[j][5] - self.rests[i][5] + 180.0) % 360.0 - 180.0
                if abs(turn) < 150.0:
                    continue
                tip_a = A[:3, :3] @ [0.0, 0.0, args.tcp] + A[:3, 3]
                tip_b = B[:3, :3] @ [0.0, 0.0, args.tcp] + B[:3, 3]
                s = -u @ (tip_a[:2] - tip_b[:2]) / 2            # offset along u at rest i
                sign = np.sign(u @ (A[:3, :3] @ [math.cos(a), math.sin(a), 0.0])[:2])
                across = u @ tip_a[:2] + s - u @ [r["x"], r["y"]]
                out += ["rests %d and %d (wrist turned %.0f deg): the gripper centre sits %.1f mm "
                        "from the flange axis along its jaw axis (%+.0f deg in the flange frame); "
                        "the object's centre line lies %.1f mm from the plan's, across it"
                        % (i + 1, j + 1, turn, s * sign, args.jaw_flange_deg, across)]
        if out:
            print("\n".join(out), flush=True)
        return out

    def report(self, pose):
        r, args = self.ref, self.args
        T = T_pose(pose)
        tip = T[:3, :3] @ [0.0, 0.0, args.tcp] + T[:3, 3]
        a = math.radians(args.jaw_flange_deg)
        jaw = T[:3, :3] @ [math.cos(a), math.sin(a), 0.0]
        jaw_deg = math.degrees(math.atan2(jaw[1], jaw[0])) % 180.0
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -T[2, 2]))))
        d = tip[:2] - [r["x"], r["y"]]
        u = np.array([math.cos(math.radians(r["jaw_deg"])), math.sin(math.radians(r["jaw_deg"]))])
        v = np.array([-u[1], u[0]])
        lines = [
            "flange pose (mean of 1 s): %s" % ", ".join("%.1f" % x for x in pose),
            "gripper axis tilt from vertical: %.1f deg" % tilt,
            "fingertips (flange + %.1f mm along its axis): x %.1f y %.1f z %.1f mm, %.1f mm above "
            "the table" % (args.tcp, tip[0], tip[1], tip[2], tip[2] - args.table_z),
            "  against the plan: %.1f mm off (%.1f along the jaws, %.1f along the object), "
            "%.1f mm higher" % (np.hypot(*d), d @ u, d @ v, tip[2] - r["z"]),
            "jaw direction if the jaws close along %.0f deg in the flange frame: %.1f deg; "
            "planned %.1f deg -> difference %.1f deg" % (
                args.jaw_flange_deg, jaw_deg, r["jaw_deg"], wrap180(jaw_deg - r["jaw_deg"])),
            "  (if the fingers were lined up across the object by eye, %s should be about %.0f)"
            % ("jaw_flange_deg", args.jaw_flange_deg - wrap180(jaw_deg - r["jaw_deg"])),
            "Measure the fingertips' height above the table: with the fingertips at %.1f mm "
            "the %.1f mm length is right." % (tip[2] - args.table_z, args.tcp),
        ]
        if args.tip_height is not None:
            c = -T[2, 2]
            lines.append("fingertips measured %.1f mm above the table -> flange to fingertips "
                         "%.1f mm (+-%.1f mm per mm measured)" % (
                             args.tip_height, (T[2, 3] - args.table_z - args.tip_height) / c,
                             1 / c))
        print("\n".join(lines), flush=True)
        return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--cls", default="ruler")
    ap.add_argument("--plan", help="x,y,z,jaw_deg of the planned grasp (skips step 1)")
    ap.add_argument("--prior", help="x,y,z,rx,ry,rz of a rest recorded before (counts as rest 1)")
    ap.add_argument("--half-turn", action="store_true",
                    help="with --prior: count only a rest with the wrist turned more than "
                    "150 deg from it and within 15 mm of its height")
    ap.add_argument("--rests", type=int, default=1,
                    help="rest poses to record; two centred with the wrist turned half a turn "
                    "give the gripper centre's offset along the jaws")
    ap.add_argument("--tcp", type=float, default=128.6, help="flange face to fingertips, mm")
    ap.add_argument("--tip-height", type=float,
                    help="fingertips' height above the table at the rest, measured, mm: "
                    "gives the flange-to-fingertip length")
    ap.add_argument("--jaw-flange-deg", type=float, default=-45.0)
    ap.add_argument("--table-z", type=float, default=-5.7)
    ap.add_argument("--min-drop", type=float, default=100.0,
                    help="mm below the start pose before a rest counts")
    ap.add_argument("--timeout", type=float, default=1800.0)
    args = ap.parse_args()
    rclpy.init()
    node = Check(args)
    if not args.plan:
        print("waiting for the sorter's plan for the %s (arm at rest, object in view) ..."
              % args.cls, flush=True)
    t_end = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and node.result is None and time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    if node.result is None:
        print("stopped before a result", flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
