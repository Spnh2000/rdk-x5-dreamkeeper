#!/usr/bin/env python3
"""Run ONE pick-and-place from the arm bridge's checked plan.
WITH --move THIS MOVES THE ARM. Without --move it only shows what it would
send. Operator at the emergency stop, nobody near the arm.

It never changes the mode, enables the arm, resets errors or changes a
setting. It needs the arm in automatic mode, enabled, without error, at rest,
and a plan from ros/fr5_bridge_node.py that passed every check (work cell,
heights, speeds, IK with the controller) and was made at this rest.

Steps (scripts/pick_plan.py): rise, look, replan, open, above, down, close,
lift, to bin, lower, release, up, home. At "replan" it waits for the bridge's
new plan from the closer view, for the same object (the bridge is locked on it,
/fr5_bridge/lock), and goes on with that plan's steps after "replan".

Every MoveL: one blocking XML-RPC MoveL with the plan's target joints, tool
and work object = the active ones (checked: zero offsets, so flange pose =
base frame). While it runs, a watchdog reads /fr5/state and calls StopMotion
(own connection) when: an error or e-stop or safety stop is reported, the
state is stale for 0.5 s, the tool is faster than 1.5x the expected speed +
10 mm/s, the flange is more than 15 mm off the straight line to the target,
or the fingertips come within 3 mm of the table. After it: the flange must
be within 2 mm of the target, at rest.

Gripper: MoveGripper (number 3, 0 % OPEN, 100 % CLOSED, as on a Robotiq
gripper), only without a gripper fault; then waits for the done flag to show
motion and a final value. After "open" the fingers must read open, and
"down" is refused unless they still do. After "close": holding if they
stopped short of closed (or the done flag says so); fully closed = missed ->
open, straight back up, stop.

While an object is carried, the watchdog also stops the arm when the
fingers close fully or the gripper reports the object dropped (fault 3).

Any stop: StopMotion, the lock cleared, the gripper left as it is (an object
in the fingers is not dropped), exit code 1.

What it does is also published on /pick_run/event (std_msgs/String JSON
{"event": ready | command | starting | pick | move | holding | missed | sorted |
failed | set_aside | paused | resumed | done | halted, ...}) for the speaker
(ros/speaker_node.py). Publishing never raises and changes nothing else.

    source /opt/tros/humble/setup.bash
    FR5_IP=<ip> python3 pick_run.py                      # show only
    FR5_IP=<ip> python3 pick_run.py --cls ruler          # show only, for the ruler
    FR5_IP=<ip> python3 pick_run.py --move --until look  # moves: up to and incl. "look"
    FR5_IP=<ip> python3 pick_run.py --move --pause-after look,lift
        # moves; after those steps waits until the file --go-file exists (then deletes it)
    FR5_IP=<ip> python3 pick_run.py --loop [--move] [--classes cup,ruler]
        # the sorting loop (scripts/sort_demo.sh starts it): shows what it sees,
        # waits for "go" typed in the terminal, then from home, one object after
        # another (from home, then the taught views): lock the bridge on the next
        # pickable object, wait for its plan (all checks + IK), run it.
        # Recoverable failures (missed grasp, object dropped while carried, plan not
        # passing, plan rejected after the closer look): back home, look again, try
        # again; MAX_ATTEMPTS per object, then set aside; when nothing else is left
        # the set-aside objects get one more round; MAX_FAILURES in a run: stop.
        # Safety stops (controller error or collision, e-stop, safety stop, stale
        # state, watchdog speed / path / table, gripper fault, refused move) end the
        # loop with the arm standing. Ends when nothing pickable is left (report).
    FR5_IP=<ip> python3 pick_run.py --up 80 [--move]
        # one MoveL straight up by 80 mm, same orientation, 10 %, checked (IK)
    FR5_IP=<ip> python3 pick_run.py --home [--move]
        # one MoveL to the taught home pose (config/workcell.json), checked the same
        # way: work cell, sideways height over the bin walls and the tallest object
        # (seen or not), IK with the controller
"""
import argparse
import collections
import json
import math
import os
import signal
import sys
import threading
import time
import xmlrpc.client

import importlib.util

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = 20003
TALLEST_OBJECT_MM = 95.0    # the white mug: objects out of view are assumed this tall
OPEN_PCT, CLOSE_PCT = 0, 100   # Jodell gripper on this controller: 0 % open, 100 % closed
MAX_ATTEMPTS = 3        # sorting loop: tries per object before it is set aside
MAX_FAILURES = 15       # sorting loop: recoverable failures in one run before it stops
BIN_ZONE_MM = 30.0      # sorting loop: an object this far beyond a bin's inner half-width
                        # (walls, margin) still counts as lying in it and is left there
MAX_TURN_DEG_S = 20.0   # fastest joint turn during a move with travel (deg/s): 45 still
                        # gave error 185 on a tilt step at global 40 %, 22 worked at 25 %
MIN_SPEED_PCT = 2.0     # slowest move speed the turn limit may set
SPLIT_TURN_DEG = 120.0  # a MoveL turning more than this runs as two checked halves
MAX_TCP_MM_S = 350.0    # TCP speed cap at any global speed (operator's rule, 2026-12-15)
MM_S_PER_PCT = 10.0         # mm/s per percent of MoveL speed at global speed 100 %: the
                            # FR5 tops out near 1000 mm/s. Measured 2026-12-14: 20 % moves
                            # at global 5 % peaked at 10-12 mm/s, a 30 % move at global 50 %
                            # was at 125 mm/s while still speeding up. (Earlier 4.8, from the
                            # first motion test, whose global speed was not known.)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Stop(Exception):
    pass


class Missed(Stop):
    """The fingers closed on nothing; the gripper is open again and the arm back up."""


class Dropped(Stop):
    """The carried object left the gripper; the arm is stopped, the gripper empty."""


class Paused(Stop):
    """Stopped by the voice command "stop": the arm stands, the gripper as it was.
    plan and index: the plan and the step to carry on with."""
    plan, index = None, None


class Rejected(Stop):
    """The plan from the closer view did not pass (or did not come); the arm stands
    at the look pose, the gripper empty."""


def proxy(ip, timeout):
    class T(xmlrpc.client.Transport):
        def make_connection(self, host):
            c = super().make_connection(host)
            c.timeout = timeout
            return c
    return xmlrpc.client.ServerProxy("http://%s:%d" % (ip, PORT), transport=T())


def ang(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def _rot(rx, ry, rz):
    """Rotation matrix of FR5 rpy (deg): Rz @ Ry @ Rx."""
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [[cc * cb, cc * sb * sa - sc * ca, cc * sb * ca + sc * sa],
            [sc * cb, sc * sb * sa + cc * ca, sc * sb * ca - cc * sa],
            [-sb, cb * sa, cb * ca]]


def turn_deg(p, q):
    """Angle (deg) of the rotation between the orientations of poses p and q."""
    A, B = _rot(*p[3:6]), _rot(*q[3:6])
    tr = sum(A[k][i] * B[k][i] for i in range(3) for k in range(3))   # trace(A^T B)
    return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0))))


def tip_of(pose, tcp):
    """Fingertip position for a flange pose (FR5 R = Rz Ry Rx), any orientation."""
    rx, ry, rz = (math.radians(v) for v in pose[3:6])
    # third column of Rz(rz) Ry(ry) Rx(rx), times tcp
    d = (math.cos(rz) * math.sin(ry) * math.cos(rx) + math.sin(rz) * math.sin(rx),
         math.sin(rz) * math.sin(ry) * math.cos(rx) - math.cos(rz) * math.sin(rx),
         math.cos(ry) * math.cos(rx))
    return [pose[i] + tcp * d[i] for i in range(3)]


def seg_dist(p, a, b):
    a, b, p = [v[:3] for v in (a, b, p)]
    ab = [b[i] - a[i] for i in range(3)]
    L2 = sum(v * v for v in ab)
    t = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, sum((p[i] - a[i]) * ab[i] for i in range(3)) / L2))
    return math.dist(p, [a[i] + t * ab[i] for i in range(3)])


class Runner(Node):
    def __init__(self, args):
        super().__init__("pick_run")
        self.args = args
        self.arm, self.arm_t, self.plan, self.plan_t = None, None, None, None
        self.status, self.table_z, self.tcp = None, None, None
        self.bin_cell = None    # the work cell whose bins the sorting loop leaves alone
        self.create_subscription(String, "/fr5/state", self.on_arm, 10)
        self.create_subscription(String, "/sorter/status", self.on_status, 10)
        self.create_subscription(String, "/fr5_bridge/plan", self.on_plan, LATCHED)
        self.pub_lock = self.create_publisher(String, "/fr5_bridge/lock", LATCHED)
        # what the run is doing, for the speaker (ros/speaker_node.py) and the log
        self.pub_event = self.create_publisher(String, "/pick_run/event", 10)
        ip = os.environ.get("FR5_IP")
        if not ip:
            raise SystemExit("set FR5_IP")
        self.ip = ip
        self.rpc = proxy(ip, 5.0)          # queries, gripper
        self.stop_rpc = proxy(ip, 2.0)     # StopMotion while a MoveL blocks
        self.locked = False
        self.pause_req, self.voice_q = False, collections.deque()
        if getattr(args, "voice", False):
            self.create_subscription(String, "/voice/command", self.on_voice, 10)

    def on_voice(self, msg):
        c = json.loads(msg.data)
        if c.get("cmd") == "stop":
            self.pause_req = True              # the watchdog stops the arm at once
            self.voice_q.clear()               # words said before "stop" do not resume
        else:
            self.voice_q.append(c)
        self.say("[voice] %s %s (%r)" % (c.get("cmd"), c.get("classes") or "", c.get("text")))

    def on_arm(self, msg):
        self.arm, self.arm_t = json.loads(msg.data), time.monotonic()

    def on_plan(self, msg):
        self.plan, self.plan_t = json.loads(msg.data), time.monotonic()

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    # --- helpers ------------------------------------------------------------
    def say(self, text):
        print(text, flush=True)

    def event(self, name, **fields):
        """/pick_run/event {"event": name, ...}. Never raises: an event that cannot
        be sent must not change what the arm does. (The first parameter must not be
        called "kind": the "failed" event has a field of that name.)"""
        try:
            self.pub_event.publish(String(data=json.dumps(dict(fields, event=name))))
        except Exception:
            pass

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.02, max(0.0, end - time.monotonic())))

    def state(self):
        rclpy.spin_once(self, timeout_sec=0.0)
        if self.arm_t is not None and time.monotonic() - self.arm_t > 0.3:
            self.spin(0.3)                  # after a pause without spinning: catch up
        a = self.arm
        if a is None or time.monotonic() - self.arm_t > 0.5 or not a.get("fresh"):
            raise Stop("arm state stale")
        return a

    def safe(self, a):
        """Reason to stop now, or None."""
        if a["error"] != [0, 0]:
            return "controller error %s" % a["error"]
        if a.get("emergency_stop"):
            return "emergency stop"
        if any(a.get("safety_stop", [0, 0])):
            return "safety stop %s" % a.get("safety_stop")
        if a.get("robot_mode") != 0:
            return "not in automatic mode (robot_mode %s)" % a.get("robot_mode")
        if not a.get("enabled"):
            return "arm not enabled"
        return None

    def stop_motion(self, reason, exc=None):
        try:
            self.stop_rpc.StopMotion()
        except Exception as e:                  # the e-stop remains the real stop
            reason += " (StopMotion failed: %s)" % e
            exc = None                          # not a clean stop: no retry
        raise (exc or Stop)(reason)

    def lock(self, plan):
        g = plan["grasp"]
        self.pub_lock.publish(String(data=json.dumps(
            {"class": plan["object"]["class"], "x": g["x"], "y": g["y"]})))
        self.locked = True

    def unlock(self):
        if self.locked:
            self.pub_lock.publish(String(data=""))
            self.spin(0.3)
            self.locked = False

    # --- readiness ------------------------------------------------------------
    def readiness(self, need_plan=True, check_gripper=None):
        t0 = time.monotonic()                       # ROS discovery can take a few s
        while (self.arm is None or (need_plan and self.plan is None)) \
                and time.monotonic() - t0 < 5.0:
            self.spin(0.1)
        self.spin(0.5)
        if need_plan and self.args.cls:                           # plan for this class, wait for it
            self.pub_lock.publish(String(data=json.dumps({"class": self.args.cls})))
            self.locked = True
            t0 = time.monotonic()
            while time.monotonic() - t0 < 10.0:
                self.spin(0.2)
                p, a = self.plan, self.state()
                if (p and p["object"]["class"] == self.args.cls
                        and p.get("still_since_ns") == a.get("still_since_ns")):
                    break
            else:
                self.say("  no plan for a %s at this rest within 10 s" % self.args.cls)
        a, p = self.state(), self.plan
        checks = []
        reason = self.safe(a)
        checks.append(("arm ready (auto mode, enabled, no error / e-stop / safety stop)",
                       reason is None, reason or "ok"))
        checks.append(("arm at rest", bool(a.get("still")), "still %s" % a.get("still")))
        sc = (a.get("speed_scale") or {}).get("auto")
        if sc is not None:
            self.say("  global speed (automatic mode) %.0f %%: a 20 %% move runs at about %.0f mm/s"
                     % (100 * sc, 20 * sc * MM_S_PER_PCT))
        checks.append(("global speed at most %.0f %% (--max-global-pct)" % self.args.max_global_pct,
                       sc is not None and 100 * sc <= self.args.max_global_pct + 0.5,
                       "%s %%" % (None if sc is None else round(100 * sc, 1))))
        tool, user = a["tool"], a["wobj"]
        t = self.rpc.GetToolCoordWithID(tool)
        w = self.rpc.GetWObjCoordWithID(user)
        zero = t[0] == 0 and w[0] == 0 and all(abs(v) < 1e-6 for v in t[1:7] + w[1:7])
        checks.append(("tool %d and work object %d have zero offsets" % (tool, user), zero,
                       "tool %s, wobj %s" % (t[1:7], w[1:7])))
        if need_plan if check_gripper is None else check_gripper:  # single moves: no gripper
            g = a.get("gripper") or {}
            idx = self.args.gripper
            checks.append(("gripper %d active, no fault" % idx,
                           bool((g.get("active", 0) >> (idx - 1)) & 1) and g.get("fault") == 0,
                           g))
            cfg = self.rpc.GetGripperConfig()
            checks.append(("controller's gripper number is %d" % idx,
                           cfg[0] == 0 and cfg[1] == idx, cfg))
        ok_plan = p is not None and p.get("ok") is True
        if need_plan:
            checks.append(("bridge plan passed every check", ok_plan,
                           "none" if p is None else "ok %s (checks %s, IK %s)" % (
                               p.get("ok"), p.get("checks_ok"), p.get("ik_ok"))))
        if need_plan and self.args.cls:
            got = p["object"]["class"] if p else None
            checks.append(("plan is for a %s" % self.args.cls, got == self.args.cls,
                           "plan for %s" % got))
        if need_plan and p is not None:
            grip = {x["step"]: x["gripper"]["pos_pct"] for x in p["steps"] if x["do"] == "gripper"}
            want = {"open": OPEN_PCT, "close": CLOSE_PCT, "release": OPEN_PCT}
            checks.append(("plan's gripper: open %d %%, close %d %%" % (OPEN_PCT, CLOSE_PCT),
                           all(grip.get(k, v) == v for k, v in want.items()), grip))
            same = (p.get("still_since_ns") == a.get("still_since_ns")
                    and math.dist(p["start"][:3], a["flange_pose"][:3]) < 2.0)
            checks.append(("plan made at this rest", same, "plan rest %s, arm rest %s" % (
                p.get("still_since_ns"), a.get("still_since_ns"))))
        for name, ok, detail in checks:
            self.say("  [%s] %-62s %s" % ("OK" if ok else "NO", name, detail))
        return all(ok for _, ok, _ in checks), tool, user

    # --- steps -----------------------------------------------------------------
    def movel(self, s, tool, user):
        a = self.state()
        start, target = list(a["flange_pose"]), s["flange"]
        if math.dist(start[:3], target[:3]) < 0.5 and all(ang(start[i], target[i]) < 0.2
                                                         for i in range(3, 6)):
            self.say("  already there")
            return
        ik = s.get("ik") or {}
        joints = ik.get("joints_deg")
        if not joints or ik.get("problems"):
            raise Stop("no checked IK for this step")
        rot = turn_deg(start, target)
        if rot > SPLIT_TURN_DEG and not s.get("half"):
            # 2026-12-15: a 180 deg turn (rz 179 -> -1) on the way to bin A ended in
            # controller error [1, 24] "command speed in the joint space of axis 2
            # exceeds the limit": a turn near 180 deg has no set direction, so the
            # controller may take another joint path than the one checked. Two
            # halves, each checked again, each with a clear direction.
            halves = self.split_halves(s, start, a["joints_deg"])
            self.say("  %.0f deg turn: in two halves of %.0f deg" % (rot, rot / 2))
            for h in halves:
                self.movel(h, tool, user)
            return
        vel = float(s["speed_pct"])
        if vel > self.args.max_speed_pct:
            raise Stop("speed %.0f %% over --max-speed-pct" % vel)
        scale = (a.get("speed_scale") or {}).get("auto", 1.0)
        if not 0.0 < scale <= 1.0:
            scale = 1.0
        if self.args.global_pct:            # the operator's setting, if the reading lags
            scale = max(scale, self.args.global_pct / 100.0)
        # TCP speed never over MAX_TCP_MM_S, whatever the global speed (operator's rule)
        v_cap = MAX_TCP_MM_S / (scale * MM_S_PER_PCT)
        if vel > v_cap:
            self.say("  slowed %.0f -> %.0f %%: TCP at most %.0f mm/s" % (vel, v_cap, MAX_TCP_MM_S))
            vel = v_cap
        # a short move with a big turn turns the joints fast: 2026-12-15 at global 40 %
        # the controller refused such moves (error 185, likely joint over-speed: the look
        # move, an 8 mm home move with a 24 deg turn, a 10 deg tilt step over bin D).
        # Slow the move so no joint turns faster than MAX_TURN_DEG_S, judged from the
        # joint angles (near a wrist singularity a small tilt is a big joint turn) and
        # from the Cartesian turn. Pure turns in place are paced by the controller.
        dist = math.dist(start[:3], target[:3])
        turn = max(ang(start[i], target[i]) for i in range(3, 6))
        cur = a.get("joints_deg")
        if cur and len(cur) == 6:
            turn = max(turn, max(abs(float(joints[i]) - float(cur[i])) for i in range(6)))
        if dist > 0.5 and turn > 2.0:
            v_max = MAX_TURN_DEG_S * dist / turn / (scale * MM_S_PER_PCT)
            if vel > v_max:
                self.say("  slowed %.0f -> %.0f %%: %.0f deg joint turn over %.0f mm" % (
                    vel, max(MIN_SPEED_PCT, v_max), turn, dist))
                vel = max(MIN_SPEED_PCT, v_max)
        args = ([float(v) for v in joints] + [float(v) for v in target]
                + [tool, user, vel, 0.0, 100.0, -1.0, 0, 0.0, 0.0, 0.0, 0.0, 0, 0,
                   0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 100.0, 0])
        if not self.args.move:
            self.say("  would send MoveL(%s)" % [round(v, 2) if isinstance(v, float) else v
                                               for v in args])
            return
        limit = 1.5 * vel * scale * MM_S_PER_PCT + 10.0
        table_z, tcp = self.table_z, self.tcp
        result = {}
        self.event("move", step=s.get("step"))    # the speaker beeps as the arm starts

        def send():
            try:
                result["err"] = proxy(self.ip, 120.0).MoveL(args)
            except Exception as e:
                result["exc"] = e
        th = threading.Thread(target=send, daemon=True)
        t0, peak = time.monotonic(), 0.0
        dist = math.dist(start[:3], target[:3])
        # the pendant's global speed scales every move (2026-12-14: 10 %, so 20 % gave
        # about 10 mm/s): time limit from the scaled speed, and progress of at least
        # 1 mm every 4 s
        timeout = 15.0 + 3.0 * dist / max(vel * scale * MM_S_PER_PCT, 0.5)
        progress = [(t0, dist)]
        th.start()
        while True:
            rclpy.spin_once(self, timeout_sec=0.01)
            try:
                a = self.state()
            except Stop as e:
                self.stop_motion(str(e))
            f = a["flange_pose"]
            speed = abs(a.get("tcp_speed_mm_s", 0.0))
            peak = max(peak, speed)
            reason = self.safe(a)
            if reason is None and speed > limit:
                reason = "tool %.0f mm/s, limit %.0f" % (speed, limit)
            if reason is None and seg_dist(f, start, target) > 15.0:
                reason = "flange %.0f mm off the straight path" % seg_dist(f, start, target)
            gs = a.get("gripper") or {}
            dropped = pausing = False
            if reason is None and self.pause_req:
                reason, pausing = "paused: voice command stop", True
            if reason is None and s.get("carry") and self.args.move and (
                    gs.get("position_pct", 0) >= CLOSE_PCT - 3 or gs.get("fault") == 3):
                # 2026-12-14: a banana slipped out of the fingers while it was lifted
                reason = "the object dropped out of the gripper (fingers at %s %%, fault %s)" % (
                    gs.get("position_pct"), gs.get("fault"))
                dropped = True
            tip_z = tip_of(f, tcp)[2]
            if reason is None and tip_z < table_z + 3.0:
                reason = "fingertips %.0f mm above the table" % (tip_z - table_z)
            now = time.monotonic()
            left = math.dist(f[:3], target[:3])
            if left < progress[-1][1] - 1.0:
                progress.append((now, left))
            if reason is None and now - progress[-1][0] > 4.0 and left > 2.0:
                reason = "no progress for 4 s, %.0f mm from the target" % left
            if reason is None and now - t0 > timeout:
                reason = "move took longer than %.0f s" % timeout
            if reason:
                self.stop_motion(reason, Paused if pausing else Dropped if dropped else None)
            if not th.is_alive():
                if "exc" in result:
                    self.stop_motion("MoveL call failed: %s" % result["exc"])
                if result.get("err") != 0:
                    self.stop_motion("MoveL refused, error %s" % result.get("err"))
                if (math.dist(f[:3], target[:3]) < 2.0 and a.get("still")
                        and all(ang(f[i], target[i]) < 1.0 for i in range(3, 6))):
                    break
        self.say("  done in %.1f s (%.0f mm, %.0f mm/s on average), peak %.0f mm/s, at %s" % (
            time.monotonic() - t0, dist, dist / max(time.monotonic() - t0, 1e-3), peak,
            [round(v, 1) for v in a["flange_pose"]]))

    def bridge_module(self):
        if getattr(self, "_bridge", None) is None:
            spec = importlib.util.spec_from_file_location(
                "fr5_bridge_node", os.path.join(os.path.dirname(HERE), "ros",
                                                "fr5_bridge_node.py"))
            self._bridge = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(self._bridge)
        return self._bridge

    def split_halves(self, s, start, start_joints):
        """The MoveL s as two MoveLs through the checked path's middle pose, both
        IK-checked from the arm's joints (read-only IK calls)."""
        bridge = self.bridge_module()
        mid = bridge.rpy_interp(list(start), list(s["flange"]), 0.5)
        h1 = dict(s, step=s["step"] + " 1/2", flange=[float(v) for v in mid], half=True)
        h2 = dict(s, step=s["step"] + " 2/2", half=True)
        h1.pop("ik", None)
        h2.pop("ik", None)
        ctl = bridge.ReadOnlyController(self.ip)
        limits = bridge.read_limits(ctl, start_joints)
        if not bridge.ik_check(ctl, limits, bridge.IK_DEFAULTS, [h1, h2], list(start),
                               start_joints):
            raise Stop("the turn in two halves did not pass the IK check: %s" % [
                (h["step"], (h.get("ik") or {}).get("problems")) for h in (h1, h2)])
        return [h1, h2]

    def gripper(self, s):
        g = s["gripper"]
        if g["index"] != self.args.gripper:
            raise Stop("plan's gripper %d is not --gripper %d" % (g["index"], self.args.gripper))
        # the controller checks the types: as the SDK sends them (rotNum is a double)
        call = (int(g["index"]), int(g["pos_pct"]), int(g["speed_pct"]), int(g["force_pct"]),
                int(g["max_time_ms"]), 0, 0, 0.0, 0, 0)
        if not self.args.move:
            self.say("  would send MoveGripper%s" % (call,))
            return None
        end = time.monotonic() + 2.0                # the fault flag flickers while idle
        while self.state()["gripper"]["fault"] != 0:
            if time.monotonic() > end:
                raise Stop("gripper fault %s" % self.state()["gripper"])
            rclpy.spin_once(self, timeout_sec=0.05)
        reason = self.safe(self.state())
        if reason:
            raise Stop(reason)
        if self.pause_req:
            raise Paused("paused: voice command stop")
        err = self.rpc.MoveGripper(*call)
        if err != 0:
            raise Stop("MoveGripper refused, error %s" % err)
        # right after a command the position can read 0 for a moment (seen
        # 2026-12-14 and in the first gripper test): wait for the done flag to show
        # motion (0), then for a final value (1, 2, 3) with the position steady
        t0, seen_moving, last, last_t = time.monotonic(), False, None, time.monotonic()
        while True:
            rclpy.spin_once(self, timeout_sec=0.02)
            gs = self.state()["gripper"]
            now = time.monotonic()
            if gs["fault"] != 0 and now - t0 > 0.3:
                raise Stop("gripper fault while moving: %s" % gs)
            if gs["motion_done"] == 0:
                seen_moving = True
            if gs["position_pct"] != last:
                last, last_t = gs["position_pct"], now
            final = gs["motion_done"] in (1, 2, 3) and now - last_t > 0.6
            # the position reading can trail the done flag (2026-12-14: 11 % read as
            # final, 0 % a moment later): opening waits for the reading to arrive
            arrived = g["pos_pct"] > 3 or gs["position_pct"] <= 3
            if final and (seen_moving or now - t0 > 1.5) and arrived:
                break
            if now - t0 > g["max_time_ms"] / 1000.0 + 1.5:
                raise Stop("gripper did not finish within %.1f s: %s" % (
                    g["max_time_ms"] / 1000, gs))
        self.say("  fingers at %d %% (0 open, 100 closed), done flag %d, %.1f s" % (
            gs["position_pct"], gs["motion_done"], time.monotonic() - t0))
        if g["pos_pct"] <= 3 and gs["position_pct"] > 3:
            raise Stop("gripper did not open (reads %d %%)" % gs["position_pct"])
        return gs

    def wait_replan(self, old):
        """The bridge's plan made at this rest, for the locked object."""
        if not self.args.move:
            self.say("  would wait for the bridge's plan from this view")
            return None
        t0 = time.monotonic()
        while time.monotonic() - t0 < 15.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            a, p = self.state(), self.plan
            if (p and p is not old and a.get("still") and p.get("locked")
                    and p.get("still_since_ns") == a.get("still_since_ns")
                    and p["object"]["class"] == old["object"]["class"]
                    and math.hypot(p["grasp"]["x"] - old["grasp"]["x"],
                                   p["grasp"]["y"] - old["grasp"]["y"]) < 40.0):
                if not p.get("ok"):
                    raise Rejected("new plan from this view did not pass: %s" % [
                        (s["step"], s.get("problems"), (s.get("ik") or {}).get("problems"))
                        for s in p["steps"] if s.get("problems") or
                        (s.get("ik") or {}).get("problems")])
                d = math.hypot(p["grasp"]["x"] - old["grasp"]["x"],
                               p["grasp"]["y"] - old["grasp"]["y"])
                self.say("  new plan: grasp x %.1f y %.1f z %.1f (%.1f mm from the first), "
                         "jaws %.0f deg" % (p["grasp"]["x"], p["grasp"]["y"], p["grasp"]["z"], d,
                                            p["grasp"]["jaw_deg"]))
                return p
        # the object may have left the picture or no longer pass as pickable from
        # here: the loop tries it again from home (and sets it aside after that)
        raise Rejected("no new plan for the object from this view within 15 s")

    def pause(self, name):
        if not self.args.move or name not in self.args.pause_after:
            return
        self.say("PAUSED after %s: waiting for %s" % (name, self.args.go_file))
        pose = list(self.state()["flange_pose"])
        while not os.path.exists(self.args.go_file):
            rclpy.spin_once(self, timeout_sec=0.1)
            a = self.state()
            reason = self.safe(a)
            if reason or math.dist(a["flange_pose"][:3], pose[:3]) > 2.0:
                raise Stop(reason or "arm moved while paused")
        os.remove(self.args.go_file)
        self.say("continuing")

    def countdown(self):
        self.event("starting")
        self.say("MOVING IN 5 s. Operator at the emergency stop, nobody near the arm.")
        for i in range(5, 0, -1):
            self.say("  %d ..." % i)
            self.spin(1.0)
            reason = self.safe(self.state())
            if reason:
                raise Stop(reason)

    def run_home(self):
        """One MoveL to the taught home pose, checked like a plan step."""
        ok, tool, user = self.readiness(need_plan=False)
        sys.path.insert(0, HERE)
        import pick_plan
        spec = importlib.util.spec_from_file_location(
            "fr5_bridge_node", os.path.join(os.path.dirname(HERE), "ros", "fr5_bridge_node.py"))
        bridge = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(bridge)
        cell = pick_plan.load_cell(self.args.workcell)
        if not (cell.get("home") or {}).get("flange"):
            raise Stop("no home pose taught")
        t0 = time.monotonic()
        while self.status is None and time.monotonic() - t0 < 5.0:   # 2 Hz topic
            self.spin(0.1)
        st = self.status
        if not st or (st.get("cell") or {}).get("table_z_mm") is None:
            raise Stop("no sorter status (table height, fingertip length)")
        self.table_z, self.tcp = st["cell"]["table_z_mm"], st["cell"]["tcp_length_mm"]
        a = self.state()
        home = [float(v) for v in cell["home"]["flange"]]
        tops = [o["base_mm"]["z_top"] for o in st.get("objects", []) if o.get("base_mm")]
        top = max(tops + [self.table_z + (cell.get("bin_wall_top_mm") or 0.0),
                          self.table_z + TALLEST_OBJECT_MM])
        steps = [{"step": "start", "do": "MoveL", "flange": [float(v) for v in a["flange_pose"]],
                  "tip_z": a["flange_pose"][2] - self.tcp, "speed_pct": 0.0, "carry": False},
                 {"step": "home", "do": "MoveL", "flange": home, "tip_z": home[2] - self.tcp,
                  "speed_pct": cell["speed_pct"]["travel"], "carry": False,
                  "why": "taught home pose"}]
        info = {"top_all_z": top, "top_others_z": top, "hang_mm": 0.0}
        ok_checks = pick_plan.check(steps, info, cell, self.table_z)
        ctl = bridge.ReadOnlyController(self.ip)
        limits = bridge.read_limits(ctl, a["joints_deg"])
        ok_ik = bridge.ik_check(ctl, limits, bridge.IK_DEFAULTS, steps[1:], a["flange_pose"],
                                a["joints_deg"])
        s, ik = steps[1], steps[1]["ik"]
        sc = (a.get("speed_scale") or {}).get("auto", 1.0)
        self.say("\nhome: from %s\n      to   %s, %.0f %% (about %.0f mm/s at global speed "
                 "%.0f %%)" % ([round(v, 1) for v in a["flange_pose"]], [round(v, 1) for v in home],
                               s["speed_pct"], s["speed_pct"] * sc * MM_S_PER_PCT, 100 * sc))
        self.say("  fingertips %.0f -> %.0f mm above the table; needs %.0f (bin walls / tallest "
                 "object + %.0f)" % (steps[0]["tip_z"] - self.table_z, s["tip_z"] - self.table_z,
                                     top + cell["clearance_mm"] - self.table_z,
                                     cell["clearance_mm"]))
        self.say("  checks: %s; IK: %d samples, |J5| >= %.0f, joint-limit margin %.0f deg, "
                 "largest joint step %.1f deg %s" % (
                     "ok" if ok_checks else [x.get("problems") for x in steps], ik["samples"],
                     ik["min_j5_deg"], ik["min_limit_margin_deg"], ik["max_step_deg"],
                     ik["problems"] or "ok"))
        if not (ok_checks and ok_ik):
            raise Stop("home move did not pass its checks")
        if self.args.move:
            if not ok:
                raise Stop("not ready")
            self.countdown()
        elif not ok:
            self.say("NOT READY: showing the command anyway")
        self.say("home     %s" % s["why"])
        self.movel(s, tool, user)
        self.say("done")

    def run_up(self):
        """One MoveL straight up by --up mm (orientation kept)."""
        ok, tool, user = self.readiness(need_plan=False)
        spec = importlib.util.spec_from_file_location(
            "fr5_bridge_node", os.path.join(os.path.dirname(HERE), "ros", "fr5_bridge_node.py"))
        bridge = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(bridge)
        t0 = time.monotonic()
        while self.status is None and time.monotonic() - t0 < 5.0:
            self.spin(0.1)
        st = self.status
        if not st or (st.get("cell") or {}).get("table_z_mm") is None:
            raise Stop("no sorter status (table height, fingertip length)")
        self.table_z, self.tcp = st["cell"]["table_z_mm"], st["cell"]["tcp_length_mm"]
        a = self.state()
        start = [float(v) for v in a["flange_pose"]]
        target = start[:2] + [start[2] + self.args.up] + start[3:]
        if target[2] > 600.0:
            raise Stop("flange z %.0f above the work cell (600)" % target[2])
        s = {"step": "up", "do": "MoveL", "flange": target, "speed_pct": 10.0,
             "tip_z": target[2] - self.tcp, "why": "straight up %.0f mm" % self.args.up}
        ctl = bridge.ReadOnlyController(self.ip)
        limits = bridge.read_limits(ctl, a["joints_deg"])
        ok_ik = bridge.ik_check(ctl, limits, bridge.IK_DEFAULTS, [s], start, a["joints_deg"])
        ik = s["ik"]
        self.say("\nup: from %s\n    to   %s, 10 %%; fingertips %.0f -> %.0f mm above the "
                 "table; IK: %d samples, |J5| >= %.0f, joint-limit margin %.0f deg %s" % (
                     [round(v, 1) for v in start], [round(v, 1) for v in target],
                     start[2] - self.tcp - self.table_z, s["tip_z"] - self.table_z,
                     ik["samples"], ik["min_j5_deg"], ik["min_limit_margin_deg"],
                     ik["problems"] or "ok"))
        if not ok_ik:
            raise Stop("up move did not pass its IK check")
        if self.args.move:
            if not ok:
                raise Stop("not ready")
            self.countdown()
        elif not ok:
            self.say("NOT READY: showing the command anyway")
        self.say("up       %s" % s["why"])
        self.movel(s, tool, user)
        self.say("done")

    def run_recover(self):
        """From a tipped pose: straight up --recover mm (orientation kept), back to
        pointing down about the fingertips in 10 deg steps, then home; all
        checked before the first move (work cell, heights, IK)."""
        ok, tool, user = self.readiness(need_plan=False)
        steps = self.recover_steps(float(self.args.recover))
        if self.args.move:
            if not ok:
                raise Stop("not ready")
            self.countdown()
        elif not ok:
            self.say("NOT READY: showing the commands anyway")
        for s_ in steps:
            self.say("%-12s %s" % (s_["step"], s_["why"]))
            self.movel(s_, tool, user)
        self.say("done")

    def recover_steps(self, up_mm, target=None, name="home"):
        """Checked steps from here to home (or target, a flange pose): straight up
        up_mm (if > 0), back to pointing down about the fingertips (if tipped),
        then the move there."""
        sys.path.insert(0, HERE)
        import numpy as np
        import pick_plan as pp
        spec = importlib.util.spec_from_file_location(
            "fr5_bridge_node", os.path.join(os.path.dirname(HERE), "ros", "fr5_bridge_node.py"))
        bridge = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(bridge)
        cell = pp.load_cell(self.args.workcell)
        t0 = time.monotonic()
        while self.status is None and time.monotonic() - t0 < 5.0:
            self.spin(0.1)
        st = self.status
        if not st or (st.get("cell") or {}).get("table_z_mm") is None:
            raise Stop("no sorter status (table height, fingertip length)")
        self.table_z, self.tcp = st["cell"]["table_z_mm"], st["cell"]["tcp_length_mm"]
        a = self.state()
        f0 = [float(v) for v in a["flange_pose"]]
        R0 = pp.Rrpy(*f0[3:])
        up = np.array([0.0, 0.0, max(0.0, float(up_mm))])
        P = np.array(f0[:3]) + R0 @ [0.0, 0.0, self.tcp] + up      # fingertips after "up"
        steps = [] if up[2] < 0.5 else [
            {"step": "up", "do": "MoveL", "flange": [f0[0], f0[1], f0[2] + up[2]] + f0[3:],
             "tip": P.tolist(), "tip_z": float(P[2]), "speed_pct": 10.0, "carry": False,
             "why": "straight up %.0f mm, orientation kept" % up[2]}]
        t = R0[:, 2]
        ang = math.degrees(math.acos(max(-1.0, min(1.0, -t[2]))))  # tool axis from straight down
        if ang > 0.5:
            k = np.cross(t, [0.0, 0.0, -1.0])
            k = k / np.linalg.norm(k)
            n = max(1, math.ceil(ang / 10.0))
            for i in range(1, n + 1):
                Ri = pp.rot(k, ang * i / n) @ R0
                F = P - Ri @ [0.0, 0.0, self.tcp]
                steps.append({"step": "upright %d/%d" % (i, n), "do": "MoveL",
                              "flange": [float(v) for v in F] + [float(v) for v in pp.rpy(Ri)],
                              "tip": P.tolist(), "tip_z": float(P[2]), "speed_pct": 10.0,
                              "carry": False, "why": "back to pointing down, fingertips held"})
        home = [float(v) for v in (target or cell["home"]["flange"])]
        # a big wrist turn while travelling can run a joint into its limit (2026-12-14:
        # from a banana grasp at rz -125 to home at +45, no IK at sample 8/34): turn the
        # wrist first, in place, in steps of at most 30 deg, then travel
        if steps:
            last = steps[-1]["flange"]
        else:
            last = f0
        base_steps = list(steps)
        turns = [[]]                            # no turn, or one each way round
        if abs(abs(last[3]) - 180.0) < 5.0 and abs(last[4]) < 5.0:   # pointing down
            d = (home[5] - last[5] + 180.0) % 360.0 - 180.0
            if abs(d) > 45.0:
                # the short way can run the wrist joint into its limit (2026-12-14: J6
                # at -137 deg, turning rz +170 would take it past -175; the long way,
                # -190, took it to +53): both ways, the one the IK accepts
                turns = []
                for dd in (d, d - math.copysign(360.0, d)):
                    n = math.ceil(abs(dd) / 30.0)
                    turns.append([{"step": "turn %d/%d" % (i, n), "do": "MoveL",
                                   "flange": list(last[:3]) + [180.0, 0.0, (
                                       last[5] + dd * i / n + 180.0) % 360.0 - 180.0],
                                   "tip": [last[0], last[1], last[2] - self.tcp],
                                   "tip_z": last[2] - self.tcp, "speed_pct": 10.0,
                                   "carry": False,
                                   "why": "wrist turned in place toward the %s pose (%+.0f deg)"
                                   % (name, dd)} for i in range(1, n + 1)])
        steps = base_steps + turns[0]
        steps.append({"step": name, "do": "MoveL", "flange": home,
                      "tip": [home[0], home[1], home[2] - self.tcp],
                      "tip_z": home[2] - self.tcp, "speed_pct": cell["speed_pct"]["travel"],
                      "carry": False, "why": "taught %s pose" % name})
        tops = [o["base_mm"]["z_top"] for o in st.get("objects", []) if o.get("base_mm")]
        top = max(tops + [self.table_z + (cell.get("bin_wall_top_mm") or 0.0),
                          self.table_z + TALLEST_OBJECT_MM])
        ok_checks = pp.check(steps, {"top_all_z": top, "top_others_z": top, "hang_mm": 0.0},
                             cell, self.table_z)
        ctl = bridge.ReadOnlyController(self.ip)
        limits = bridge.read_limits(ctl, a["joints_deg"])
        ok_ik = bridge.ik_check(ctl, limits, bridge.IK_DEFAULTS, steps, f0, a["joints_deg"])
        if not ok_ik and len(turns) > 1:        # the wrist turned the other way round
            steps = base_steps + turns[1] + steps[len(base_steps) + len(turns[0]):]
            ok_checks = pp.check(steps, {"top_all_z": top, "top_others_z": top,
                                         "hang_mm": 0.0}, cell, self.table_z)
            ok_ik = bridge.ik_check(ctl, limits, bridge.IK_DEFAULTS, steps, f0, a["joints_deg"])
        self.say("\nto %s: tool axis %.0f deg from pointing down; fingertips %.0f -> %.0f mm "
                 "above the table" % (name, ang, (np.array(f0[:3]) + R0 @ [0, 0, self.tcp])[2]
                                      - self.table_z, P[2] - self.table_z))
        for s_ in steps:
            ik = s_.get("ik") or {}
            self.say("  %-12s flange %s | IK %s%s" % (
                s_["step"], [round(v, 1) for v in s_["flange"]],
                "ok" if ik and not ik.get("problems") else ik.get("problems", "not checked"),
                "".join(" | " + q for q in s_.get("problems", []))))
        if not (ok_checks and ok_ik):
            raise Stop("recovery did not pass its checks")
        return steps

    def run_tilt_release(self):
        """Holding an object over a bin, flange pointing down: tip it 90 deg about
        the jaw axis (fingertips held; the end away from the camera goes down, so
        the camera ends above the flange), lower --tilt-release mm, open, back up,
        tip back, home. All checked before the first move (work cell, IK)."""
        ok, tool, user = self.readiness(need_plan=False)
        sys.path.insert(0, HERE)
        import numpy as np
        import pick_plan as pp
        import grasp_plan as gp
        from camera_model import CameraModel
        spec = importlib.util.spec_from_file_location(
            "fr5_bridge_node", os.path.join(os.path.dirname(HERE), "ros", "fr5_bridge_node.py"))
        bridge = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(bridge)
        cell = pp.load_cell(self.args.workcell)
        X = CameraModel(os.path.join(os.path.dirname(HERE), "config")).X
        t0 = time.monotonic()
        while self.status is None and time.monotonic() - t0 < 5.0:
            self.spin(0.1)
        st = self.status
        if not st or (st.get("cell") or {}).get("table_z_mm") is None:
            raise Stop("no sorter status (table height, fingertip length)")
        self.table_z, self.tcp = st["cell"]["table_z_mm"], st["cell"]["tcp_length_mm"]
        a = self.state()
        f0 = [float(v) for v in a["flange_pose"]]
        Rc = pp.Rrpy(*f0[3:])
        P = np.array(f0[:3]) + Rc @ [0.0, 0.0, self.tcp]      # fingertips, held
        jf = math.radians(gp.PARAMS["jaw_flange_deg"])
        tilt0 = math.degrees(math.acos(max(-1.0, min(1.0, -Rc[2, 2]))))
        a0 = 0.0
        if tilt0 <= 5.0:
            R0 = Rc
        elif tilt0 <= 20.0:
            # stopped part-way through a tilt (2026-12-15: error 185 at 9 of 10 deg):
            # find the downward pose and the angle about the jaw axis it was tipped by,
            # then go on in that direction
            yaw0 = f0[5]
            best = None
            for dz in np.arange(-15.0, 15.01, 0.1):
                Rd = pp.Rrpy(180.0, 0.0, yaw0 + dz)
                jd = Rd @ [math.cos(jf), math.sin(jf), 0.0]
                for sgn in (1.0, -1.0):
                    e = float(np.linalg.norm(pp.rot(jd, sgn * tilt0) @ Rd - Rc))
                    if best is None or e < best[0]:
                        best = (e, Rd, sgn * tilt0)
            if math.degrees(best[0]) > 2.0:
                raise Stop("the flange is tilted %.0f deg, but not about the jaw axis" % tilt0)
            R0, a0 = best[1], best[2]
            self.say("  tipped %.1f deg about the jaw axis already: going on from there" % a0)
        else:
            raise Stop("the flange does not point down (tilted %.0f deg)" % tilt0)
        j = R0 @ [math.cos(jf), math.sin(jf), 0.0]
        perp = R0 @ [-math.sin(jf), math.cos(jf), 0.0]
        cam_side = 1.0 if (R0 @ X[:3, 3]) @ perp > 0 else -1.0
        u = -cam_side * perp                              # this end goes down
        phi = max((90.0, -90.0), key=lambda ang: -(pp.rot(j, ang) @ u)[2])
        if a0 and a0 * phi < 0:
            raise Stop("tipped %.0f deg the other way (camera end down): not going on" % a0)
        n = 9
        Rs = [pp.rot(j, phi * k / n) @ R0 for k in range(n + 1)]
        k0 = int(abs(a0) // (90.0 / n))                   # steps already done
        Rs_go = [(k, Rs[k]) for k in range(k0 + 1, n + 1)]
        drop = float(self.args.tilt_release)
        g = cell["gripper"]

        def mv(name, tip, R, carry, why, speed=10.0):
            F = np.asarray(tip, float) - R @ [0.0, 0.0, self.tcp]
            return {"step": name, "do": "MoveL", "carry": carry, "speed_pct": speed,
                    "flange": [float(v) for v in F] + [float(v) for v in pp.rpy(R)],
                    "tip": [float(v) for v in tip], "tip_z": float(tip[2]), "why": why}
        steps = [mv("tilt %d/%d" % (k, n), P, R, True, "tipping %.0f deg, fingertips held"
                    % (phi * k / n)) for k, R in Rs_go]
        low = P - [0.0, 0.0, drop]
        steps.append(mv("lower", low, Rs[n], True, "down %.0f mm, hanging into the bin" % drop))
        steps.append({"step": "release", "do": "gripper", "why": "open",
                      "gripper": {"index": g["index"], "pos_pct": g["open_pct"],
                                  "speed_pct": g["speed_pct"], "force_pct": 50,
                                  "max_time_ms": g["max_time_ms"], "expect": "open"}})
        steps.append(mv("up", P, Rs[n], False, "back up %.0f mm" % drop))
        steps += [mv("untilt %d/%d" % (n - k, n), P, Rs[k], False, "tipping back")
                  for k in range(n - 1, -1, -1)]
        home = [float(v) for v in cell["home"]["flange"]]
        steps.append({"step": "home", "do": "MoveL", "flange": home, "carry": False,
                      "tip": [home[0], home[1], home[2] - self.tcp], "tip_z": home[2] - self.tcp,
                      "speed_pct": cell["speed_pct"]["travel"], "why": "taught home pose"})
        cam_up = (Rs[n] @ X[:3, 3])[2]
        top = self.table_z + (cell.get("bin_wall_top_mm") or 0.0)
        ok_checks = pp.check(steps, {"top_all_z": top, "top_others_z": top, "hang_mm": 0.0},
                             cell, self.table_z) and cam_up > 50.0
        ctl = bridge.ReadOnlyController(self.ip)
        limits = bridge.read_limits(ctl, a["joints_deg"])
        ok_ik = bridge.ik_check(ctl, limits, bridge.IK_DEFAULTS, steps, f0, a["joints_deg"])
        self.say("\ntilt-release: fingertips %.0f mm above the table, lowered to %.0f; camera "
                 "%.0f mm above the flange when tipped" % (P[2] - self.table_z,
                                                          low[2] - self.table_z, cam_up))
        for s_ in steps:
            ik = s_.get("ik") or {}
            if s_["do"] == "MoveL":
                self.say("  %-11s flange %s | IK %s%s" % (
                    s_["step"], [round(v, 1) for v in s_["flange"]],
                    "ok" if ik and not ik.get("problems") else ik.get("problems", "not checked"),
                    "".join(" | " + q for q in s_.get("problems", []))))
            else:
                self.say("  %-11s %s" % (s_["step"], s_["why"]))
        if not (ok_checks and ok_ik):
            raise Stop("tilt-release did not pass its checks")
        if self.args.move:
            if not ok:
                raise Stop("not ready")
            self.countdown()
        elif not ok:
            self.say("NOT READY: showing the commands anyway")
        for s_ in steps:
            self.say("%-11s %s" % (s_["step"], s_["why"]))
            if s_["do"] == "MoveL":
                self.movel(s_, tool, user)
            else:
                self.gripper(s_)
        self.say("done")

    def run_place_held(self):
        """The arm stopped while carrying an object (gripper holding, flange
        pointing down): put it into its class's bin as a pick would (flat, or
        turned onto the bin's diagonal), then home. Not for tipped objects."""
        cls = self.args.place_held
        bins = {"cup": "A", "banana": "B", "rpi_case": "C", "rdkx5_case": "C", "ruler": "D"}
        length = {"cup": 94.0, "rpi_case": 97.0, "rdkx5_case": 126.0}
        height = {"cup": 70.0, "rpi_case": 63.0, "rdkx5_case": 70.0}
        if cls not in length:
            raise Stop("--place-held: only cup, rpi_case, rdkx5_case (no tipped release)")
        ok, tool, user = self.readiness(need_plan=False, check_gripper=True)
        sys.path.insert(0, HERE)
        import numpy as np
        import pick_plan as pp
        import grasp_plan as gp
        from camera_model import CameraModel
        spec = importlib.util.spec_from_file_location(
            "fr5_bridge_node", os.path.join(os.path.dirname(HERE), "ros", "fr5_bridge_node.py"))
        bridge = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(bridge)
        cell = pp.load_cell(self.args.workcell)
        X = CameraModel(os.path.join(os.path.dirname(HERE), "config")).X
        t0 = time.monotonic()
        while self.status is None and time.monotonic() - t0 < 5.0:
            self.spin(0.1)
        st = self.status
        if not st or (st.get("cell") or {}).get("table_z_mm") is None:
            raise Stop("no sorter status")
        self.table_z, self.tcp = st["cell"]["table_z_mm"], st["cell"]["tcp_length_mm"]
        a = self.state()
        gs = a.get("gripper") or {}
        if not (gs.get("motion_done") == 2 or gs.get("position_pct", 100) < 97):
            raise Stop("the gripper is not holding anything: %s" % gs)
        f0 = [float(v) for v in a["flange_pose"]]
        if math.degrees(math.acos(max(-1.0, min(1.0, -pp.Rrpy(*f0[3:])[2, 2])))) > 5.0:
            raise Stop("the flange does not point down")
        rz = f0[5]
        jaw = rz - gp.PARAMS["jaw_flange_deg"]
        g = {"rz_deg": rz, "jaw_deg": jaw % 180.0, "rule": "handle" if cls == "cup" else "across",
             "obj": {"length_mm": length[cls], "axis_deg": (jaw + 90.0) % 180.0,
                     "reach_mm": length[cls] / 2, "body_dir_deg": 0.0, "body_off_mm": 0.0}}
        b = cell["bins"][bins[cls]]["flange"]
        pl = pp.placement(g, cell, X, b[:2])
        if pl["mode"] not in ("flat", "diagonal"):
            raise Stop("placement %s: %s" % (pl["mode"], pl["why"]))
        depth = gp.PARAMS["depth_mm"].get("cup_handle" if cls == "cup" else cls, 20.0)
        hang = height[cls] - depth + cell["extra_hang_mm"].get(cls, 0.0)
        tip_now = tip_of(f0, self.tcp)[2]
        wall_z = self.table_z + (cell.get("bin_wall_top_mm") or 0.0)
        tip_bin = max(tip_now, b[2] - self.tcp, wall_z + cell["clearance_mm"] + hang)
        sp = cell["speed_pct"]

        def mv(name, x, y, tz, r, speed, carry, why):
            return {"step": name, "do": "MoveL", "carry": carry, "speed_pct": speed,
                    "flange": [x, y, tz + self.tcp, 180.0, 0.0, r], "tip": [x, y, tz],
                    "tip_z": tz, "why": why}
        steps = []
        if tip_bin > tip_now + 0.5:
            steps.append(mv("lift", f0[0], f0[1], tip_bin, rz, sp["lift"], True, "straight up"))
        steps.append(mv("to bin", b[0], b[1], tip_bin, pl["rz"], sp["travel"], True,
                        "over bin %s; %s" % (bins[cls], pl["why"])))
        if b[2] - self.tcp < tip_bin - 0.5:
            steps.append(mv("lower", b[0], b[1], b[2] - self.tcp, pl["rz"], sp["bin"], True,
                            "to the taught release height"))
        gr = cell["gripper"]
        steps.append({"step": "release", "do": "gripper", "why": "open",
                      "gripper": {"index": gr["index"], "pos_pct": gr["open_pct"],
                                  "speed_pct": gr["speed_pct"], "force_pct": 50,
                                  "max_time_ms": gr["max_time_ms"], "expect": "open"}})
        if b[2] - self.tcp < tip_bin - 0.5:
            steps.append(mv("up", b[0], b[1], tip_bin, pl["rz"], sp["bin"], False, "straight up"))
        home = [float(v) for v in cell["home"]["flange"]]
        steps.append({"step": "home", "do": "MoveL", "flange": home, "carry": False,
                      "tip": [home[0], home[1], home[2] - self.tcp], "tip_z": home[2] - self.tcp,
                      "speed_pct": sp["travel"], "why": "taught home pose"})
        top = max([o["base_mm"]["z_top"] for o in st.get("objects", []) if o.get("base_mm")]
                  + [wall_z, self.table_z + TALLEST_OBJECT_MM])
        ok_checks = pp.check(steps, {"top_all_z": top, "top_others_z": top, "hang_mm": hang},
                             cell, self.table_z)
        ctl = bridge.ReadOnlyController(self.ip)
        limits = bridge.read_limits(ctl, a["joints_deg"])
        ok_ik = bridge.ik_check(ctl, limits, bridge.IK_DEFAULTS, steps, f0, a["joints_deg"])
        self.say("\nplace-held %s -> bin %s (%s):" % (cls, bins[cls], pl["why"]))
        for s_ in steps:
            ik = s_.get("ik") or {}
            self.say("  %-8s %s%s" % (s_["step"], [round(v, 1) for v in s_["flange"]]
                                      if s_["do"] == "MoveL" else s_["why"],
                                      (" | IK " + ("ok" if not ik.get("problems") else
                                                   str(ik["problems"]))) if ik else "")
                     + "".join(" | " + q for q in s_.get("problems", [])))
        if not (ok_checks and ok_ik):
            raise Stop("place-held did not pass its checks")
        if self.args.move:
            if not ok:
                raise Stop("not ready")
            self.countdown()
        for s_ in steps:
            self.say("%-8s %s" % (s_["step"], s_["why"]))
            if s_["do"] == "MoveL":
                self.movel(s_, tool, user)
            else:
                self.gripper(s_)
        self.say("done")

    # --- the sorting loop ------------------------------------------------------
    def fresh_status(self, rest, wait_s):
        """The sorter's status at this arm rest, after its objects settled
        (stable, heights measured: the bridge's HEIGHT_WAIT_S), or None."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait_s:
            self.spin(0.2)
            a, st = self.state(), self.status
            if not (a.get("still") and st and st.get("arm") and st["arm"].get("still")):
                continue
            age = (a.get("stamp_ns", 0) - (a.get("still_since_ns") or 0)) / 1e9
            if age >= 3.5:
                return st
        return None

    def in_bin(self, o):
        """Name of the taught bin the object lies in, else None. Since 2026-12-17 the
        home view shows the bins, and the sorter does not know them: an object already
        sorted must not be picked out of its bin again. A bin's square: its taught
        centre +- (bin_inner_mm / 2 + BIN_ZONE_MM), turned by bin_yaw_deg."""
        cell = self.bin_cell or {}
        p = o.get("base_mm") or o.get("grasp") or {}
        if p.get("x") is None or p.get("y") is None:
            return None
        half = (cell.get("bin_inner_mm") or 120.0) / 2.0 + BIN_ZONE_MM
        yaw = math.radians(cell.get("bin_yaw_deg") or 0.0)
        for name, b in sorted((cell.get("bins") or {}).items()):
            if not (b or {}).get("flange"):
                continue
            dx, dy = p["x"] - b["flange"][0], p["y"] - b["flange"][1]
            u, v = dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)
            if abs(u) <= half and abs(v) <= half:
                return name
        return None

    def eligible(self, st, skipped):
        """Pickable objects of the loop's classes, not skipped (same class within
        40 mm), not lying in a bin; the sorter's own choice first."""
        out = []
        for o in st.get("objects", []):
            g = o.get("grasp")
            if o["class"] not in self.args.classes or not o.get("graspable") or not g:
                continue
            if any(k[0] == o["class"] and math.hypot(g["x"] - k[1], g["y"] - k[2]) < 40.0
                   for k in skipped):
                continue
            if self.in_bin(o):
                continue
            out.append(o)
        nxt = (st.get("next") or {}).get("id")
        return sorted(out, key=lambda o: o["id"] != nxt)

    def plan_for(self, o, rest):
        """Lock the bridge on this object and wait for its plan from this rest."""
        g = o["grasp"]
        self.pub_lock.publish(String(data=json.dumps({"class": o["class"], "x": g["x"],
                                                      "y": g["y"]})))
        self.locked = True
        t0 = time.monotonic()
        while time.monotonic() - t0 < 20.0:
            self.spin(0.2)
            p = self.plan
            if (p and p.get("locked") and p.get("still_since_ns") == rest
                    and p["object"]["class"] == o["class"]
                    and math.hypot(p["grasp"]["x"] - g["x"], p["grasp"]["y"] - g["y"]) < 40.0):
                return p
        return None

    def at_home(self, cell, pose=None):
        f, h = self.state()["flange_pose"], pose or cell["home"]["flange"]
        return math.dist(f[:3], h[:3]) < 5.0 and all(ang(f[i], h[i]) < 2.0 for i in range(3, 6))

    def go_home(self, tool, user, cell, pose=None, name="home"):
        """Checked: straight up if the fingertips are low, upright if tipped, then to
        home (or another taught view)."""
        a = self.state()
        f = a["flange_pose"]
        tip_z = tip_of(f, self.tcp)[2]
        need = self.table_z + (cell.get("bin_wall_top_mm") or 0.0) + cell["clearance_mm"] + 5.0
        steps = self.recover_steps(max(0.0, need - tip_z), pose, name)
        for s_ in steps:
            self.say("%-12s %s" % (s_["step"], s_["why"]))
            self.movel(s_, tool, user)

    def scene(self, st, skipped=()):
        rows = []
        for o in st.get("objects", []):
            if o["class"] not in self.args.classes:
                continue
            h = o.get("height") or {}
            ok = o.get("graspable") and o.get("grasp")
            inside = self.in_bin(o)
            rows.append("  %-10s #%-4d -> bin %s  %s" % (
                o["class"], o["id"], o.get("bin", "?"),
                "lies in bin %s: left there" % inside if inside else
                "pickable (%s, height %s mm %s)" % ((o.get("grasp") or {}).get("rule"),
                                                    h.get("mm"), h.get("src")) if ok
                else "not pickable: " + ", ".join(o.get("why_not") or ["no grasp"])))
        return "\n".join(rows) or "  (no objects of these classes in view)"

    def confirm_start(self):
        if self.args.yes:
            return
        if not sys.stdin.isatty():
            raise Stop("the loop needs a terminal to confirm the start (or --yes)")
        self.say("\nThe arm will now pick and sort these objects one after another until "
                 "none is left.\nOperator at the emergency stop, nobody near the arm. "
                 "Ctrl+C stops the arm at any time.")
        if input("Type go and Enter to start: ").strip().lower() != "go":
            raise Stop("not started")

    def look_around(self, views, cell, tool, user, skipped):
        """Home first, then the other views, until one shows something pickable.
        Returns (candidates, status, rest)."""
        cands, st, rest = [], None, None
        for vname, vpose in views:
            if not self.at_home(cell, vpose):
                self.say("\n-- to %s" % vname)
                self.go_home(tool, user, cell, vpose, vname)
            rest = self.state().get("still_since_ns")
            st = self.fresh_status(rest, 20.0)
            if st is None:
                raise Stop("no settled view from %s within 20 s" % vname)
            cands = self.eligible(st, skipped)
            t_wait = time.monotonic()
            while not cands and time.monotonic() - t_wait < 8.0:
                # look again after a moment: 3 s, or up to 8 s while objects of the
                # loop's classes are only "not stable" (2026-12-15 at global 40 % the
                # arm arrived before tracking had settled and the loop ended early)
                self.spin(1.0)
                st = self.status or st
                cands = self.eligible(st, skipped)
                settling = any(o.get("why_not") == ["not stable"]
                               and (not self.args.classes or o.get("class") in self.args.classes)
                               for o in st.get("objects", []))
                if not settling and time.monotonic() - t_wait >= 3.0:
                    break
            if cands:
                break
            self.say("   nothing pickable from %s" % vname)
        return cands, st, rest

    def gripper_active(self):
        g = self.state().get("gripper") or {}
        return bool((g.get("active", 0) >> (self.args.gripper - 1)) & 1) and g.get("fault") == 0

    def activate_gripper(self):
        """--activate-gripper (with --move): the gripper is inactive after every
        power-on. Activates it as the pendant does (reset, then activate); the
        fingers open and close once while it calibrates. Only the gripper moves."""
        if self.gripper_active():
            return True
        idx = self.args.gripper
        self.say("gripper %d inactive: activating it (the fingers move)" % idx)
        err = self.rpc.ActGripper(idx, 0)
        self.spin(1.0)
        err = err or self.rpc.ActGripper(idx, 1)
        if err != 0:
            self.say("  ActGripper refused, error %s" % err)
            return False
        end = time.monotonic() + 15.0
        while time.monotonic() < end:
            self.spin(0.2)
            if self.gripper_active():
                self.spin(1.0)
                self.say("  gripper %d active (%s, controller config %s)"
                         % (idx, self.state()["gripper"], self.rpc.GetGripperConfig()))
                return True
        self.say("  gripper %d did not become active: %s" % (idx, self.state()["gripper"]))
        return False

    def gripper_holding(self):
        # fully closed (>= 97 %) is empty, whatever the flag says: seen at 100 % with
        # flag 2 after the fingers were closed on nothing (2026-12-15)
        g = self.state().get("gripper") or {}
        return g.get("motion_done") == 2 and 3 < g.get("position_pct", 0) < 97

    def wait_resume(self):
        """Paused by a voice "stop": waits for "start" or a class word (which also
        sets the classes for after the current pick)."""
        self.say("   PAUSED: say \"start\" (or a class word) to carry on")
        self.event("paused")
        while True:
            self.spin(0.2)
            while self.voice_q:
                c = self.voice_q.popleft()
                if c.get("cmd") in ("start", "sort"):
                    if c.get("classes"):
                        self.args.classes = list(c["classes"])
                    self.pause_req = False
                    self.say("   carrying on (classes: %s)" % ", ".join(self.args.classes))
                    self.event("resumed", classes=self.args.classes)
                    return

    def run_plan(self, plan, tool, user):
        """execute(), carrying on after a voice pause where it stopped, if the arm
        was not moved in between."""
        start = 0
        while True:
            try:
                return self.execute(plan, tool, user, start)
            except Paused as e:
                # the arm brakes for a moment after StopMotion: the pose to compare
                # with is the one it comes to rest at (2026-12-15: refused after a
                # stop while carrying, the arm had rolled on a few mm)
                end = time.monotonic() + 5.0
                self.spin(0.5)
                while not self.state().get("still") and time.monotonic() < end:
                    self.spin(0.1)
                pose = list(self.state()["flange_pose"])
                self.wait_resume()
                a = self.state()
                reason = self.safe(a)
                if reason:
                    raise Stop("cannot carry on after the pause: %s" % reason)
                if math.dist(a["flange_pose"][:3], pose[:3]) > 5.0:
                    raise Stop("the arm was moved during the pause: not carrying on")
                plan, start = e.plan, e.index
                self.say("   carrying on with step %s" % plan["steps"][start]["step"])

    def run_voice(self):
        """Waits for voice commands (ros/voice_node.py): "start" sorts every class,
        a class word only those, "stop" pauses. Between runs it waits; a run that
        stops (not ready, an error, ...) waits for the next command."""
        activate = self.args.activate_gripper and self.args.move
        if activate:                           # at boot: as soon as the arm state comes
            t0 = time.monotonic()
            while time.monotonic() - t0 < 60.0:
                try:
                    self.activate_gripper()
                    break
                except Stop:                   # arm state not there yet
                    self.spin(1.0)
        self.say("voice mode: say start, stop, or a class word (config/voice.json)")
        # "Sorter ready." tells the operator when to speak: give ROS discovery up to
        # 5 s to connect the speaker first (2026-12-15: sent at once, it was lost)
        end = time.monotonic() + 5.0
        while self.pub_event.get_subscription_count() == 0 and time.monotonic() < end:
            self.spin(0.1)
        self.event("ready")
        while True:
            self.spin(0.2)
            if not self.voice_q:
                continue
            c = self.voice_q.popleft()
            if c.get("cmd") not in ("start", "sort") or not c.get("classes"):
                continue                       # "stop" while idle: nothing to do
            self.args.classes = list(c["classes"])
            self.pause_req = False
            self.event("command", classes=self.args.classes)
            try:
                if activate:                   # e.g. after an e-stop or a power cut
                    self.activate_gripper()
                self.run_loop()
            except Stop as e:
                if self.args.move:
                    try:
                        self.stop_rpc.StopMotion()
                    except Exception:
                        pass
                self.say("STOPPED: %s\nwaiting for the next command" % e)
                self.event("halted", reason=str(e))
            finally:
                self.unlock()

    def run_loop(self):
        """Picks and sorts every pickable object of --classes, one after another,
        from home, until none is left (see the module text)."""
        ok, tool, user = self.readiness(need_plan=False, check_gripper=True)
        sys.path.insert(0, HERE)
        import pick_plan as pp
        cell = pp.load_cell(self.args.workcell)
        self.bin_cell = cell
        if not (cell.get("home") or {}).get("flange"):
            raise Stop("no home pose taught")
        t0 = time.monotonic()
        while self.status is None and time.monotonic() - t0 < 5.0:
            self.spin(0.1)
        st = self.status
        if not st or (st.get("cell") or {}).get("table_z_mm") is None:
            raise Stop("no sorter status")
        self.table_z, self.tcp = st["cell"]["table_z_mm"], st["cell"]["tcp_length_mm"]
        self.say("\nClasses: %s. In view now:\n%s" % (", ".join(self.args.classes),
                                                        self.scene(st)))
        if not self.args.move:
            self.say("\nshow only: the loop needs --move")
            return
        if not ok:
            raise Stop("not ready")
        if not self.args.voice:
            self.confirm_start()
        if self.gripper_holding():
            raise Stop("the gripper is holding something: take it out first")
        self.countdown()
        sorted_, skipped, attempts, failures = [], [], {}, []
        second_chance = False
        views = [("home", cell["home"]["flange"])] + [
            ("view %s" % k, v["flange"]) for k, v in sorted((cell.get("views") or {}).items())
            if v and v.get("flange")]
        t_start = time.monotonic()
        while True:
            if self.pause_req:
                self.wait_resume()
            while self.voice_q:                # "banana" during a pick: bananas next
                c = self.voice_q.popleft()
                if c.get("cmd") in ("start", "sort") and c.get("classes"):
                    self.args.classes = list(c["classes"])
                    second_chance, skipped = False, []
                    self.say("   next: %s" % ", ".join(self.args.classes))
                    self.event("command", classes=self.args.classes)
            cands = []
            try:
                cands, st, rest = self.look_around(views, cell, tool, user, skipped)
            except Paused:
                continue
            if not cands and skipped and not second_chance:
                # things may have moved (a dropped banana, a nudged mug): the set-aside
                # objects get one more round
                self.say("\n-- second chance for %d set-aside object(s)" % len(skipped))
                second_chance, skipped = True, []
                attempts = {k: MAX_ATTEMPTS - 1 for k in attempts}
                continue
            if not cands:
                break
            o = cands[0]
            g = o["grasp"]
            key = (o["class"], g["x"], g["y"])
            akey = (o["class"], round(g["x"] / 40), round(g["y"] / 40))
            self.say("\n== %d. %s #%d -> bin %s (grasp at x %.0f y %.0f, %s)" % (
                len(sorted_) + 1, o["class"], o["id"], o["bin"], g["x"], g["y"], g.get("rule")))
            self.event("pick", cls=o["class"], bin=o["bin"])
            why = None
            plan = self.plan_for(o, rest)
            if plan is None or not plan.get("ok"):
                why = "no plan from the bridge" if plan is None else "its plan did not pass: %s" % [
                    (s_["step"], s_.get("problems") or (s_.get("ik") or {}).get("problems"))
                    for s_ in plan["steps"] if s_.get("problems") or
                    (s_.get("ik") or {}).get("problems")][:2]
            else:
                try:
                    self.run_plan(plan, tool, user)
                    sorted_.append("%s -> %s" % (o["class"], o["bin"]))
                    self.say("   sorted (%d so far, %.0f s)" % (len(sorted_),
                                                                time.monotonic() - t_start))
                    self.event("sorted", cls=o["class"], bin=o["bin"], count=len(sorted_))
                except (Rejected, Missed, Dropped) as e:   # recoverable: retry from home
                    why = str(e)
                    self.event("failed", cls=o["class"], kind=type(e).__name__.lower(),
                               reason=why[:200])
            self.unlock()
            if why is None:
                continue
            n = attempts[akey] = attempts.get(akey, 0) + 1
            if why.startswith("no new plan for the object from this view"):
                # seen from the view, gone from straight above (2026-12-15: a weak
                # detection at the image edge, 15 such tries ended a run): no grasp was
                # tried, so set it aside now and do not count it toward MAX_FAILURES
                n = attempts[akey] = MAX_ATTEMPTS
                self.say("   lost from straight above (a weak detection): set aside")
            else:
                failures.append("%s: %s" % (o["class"], why[:100]))
            self.say("   failed (attempt %d of %d): %s" % (n, MAX_ATTEMPTS, why))
            if len(failures) >= MAX_FAILURES:
                raise Stop("%d failures in this run: stopping (last: %s)" % (len(failures), why))
            if n >= MAX_ATTEMPTS:
                skipped.append(key + (why[:120],))
                self.say("   set aside after %d attempts" % n)
                self.event("set_aside", cls=o["class"])
        if not self.at_home(cell):
            self.go_home(tool, user, cell)
        self.say("\n== done in %.0f s: %d sorted%s" % (
            time.monotonic() - t_start, len(sorted_),
            "".join("\n   " + x for x in sorted_)))
        self.event("done", sorted=len(sorted_), skipped=len(skipped))
        if skipped:
            self.say("skipped:" + "".join("\n   %s at x %.0f y %.0f: %s" % k for k in skipped))
        st_end = self.fresh_status(self.state().get("still_since_ns"), 15.0) or self.status or st
        self.say("left in view:\n" + self.scene(st_end))

    def run(self):
        if self.args.voice:
            return self.run_voice()
        if self.args.place_held:
            return self.run_place_held()
        if self.args.loop:
            return self.run_loop()
        if self.args.tilt_release is not None:
            return self.run_tilt_release()
        if self.args.recover:
            return self.run_recover()
        if self.args.up:
            return self.run_up()
        if self.args.home:
            return self.run_home()
        ok, tool, user = self.readiness()
        plan = self.plan
        if plan is None:
            raise Stop("no plan from the bridge")
        self.table_z, self.tcp = plan["table_z_mm"], plan["tcp_length_mm"]
        if not ok:
            if self.args.move:
                raise Stop("not ready")
            self.say("NOT READY: showing the commands anyway")
        o = plan["object"]
        self.say("\n%s #%d -> bin %s, %s" % (o["class"], o["id"], o["bin"],
                                             "MOVING" if self.args.move else "show only"))
        if self.args.move:
            self.event("pick", cls=o["class"], bin=o["bin"])
        if self.args.move:
            self.countdown()
            self.lock(plan)
        self.execute(plan, tool, user)
        self.unlock()
        self.say("done")

    def execute(self, plan, tool, user, start=0):
        """Runs a checked plan's steps from step start (replanning at "replan").
        A voice "stop" raises Paused with the plan and the step to carry on with."""
        steps, i = plan["steps"], start
        try:
            return self._execute(plan, tool, user, steps, i)
        except Paused as e:
            if e.plan is None:
                e.plan, e.index = self._cur
            raise

    def _execute(self, plan, tool, user, steps, i):
        o = plan["object"]
        while i < len(steps):
            self._cur = (plan, i)
            if self.pause_req:
                raise Paused("paused: voice command stop")
            s = steps[i]
            self.say("%-8s %s" % (s["step"], s.get("why", "")))
            if s["do"] == "MoveL":
                if s["step"] == "down" and self.args.move:
                    gs = self.state()["gripper"]
                    if gs["position_pct"] > 3 or gs["motion_done"] not in (1, 3):
                        raise Stop("not going down: the gripper does not read open (%s)" % gs)
                self.movel(s, tool, user)
            elif s["do"] == "gripper":
                gs = self.gripper(s)
                if s["step"] == "close" and gs is not None:
                    holding = gs["motion_done"] == 2 or gs["position_pct"] < 97
                    if not holding:
                        self.say("  MISSED: fingers fully closed")
                        self.event("missed", cls=o["class"])
                        self.gripper(dict(s, gripper=dict(s["gripper"], pos_pct=0)))
                        above = next(x for x in steps if x["step"] == "above")
                        self.movel(dict(above, speed_pct=min(above["speed_pct"], 10.0)),
                                   tool, user)
                        raise Missed("missed the %s" % o["class"])
                    self.say("  holding")
                    self.event("holding", cls=o["class"])
            elif s["do"] == "wait" and s["step"] == "dwell":
                end = time.monotonic() + float(s.get("seconds", 1.0))
                while time.monotonic() < end:       # the sorter takes this view
                    rclpy.spin_once(self, timeout_sec=0.05)
                    reason = self.safe(self.state()) if self.args.move else None
                    if reason:
                        raise Stop(reason)
            elif s["do"] == "wait":
                new = self.wait_replan(plan)
                if new is not None:
                    plan = self.plan = new
                    steps = new["steps"]
                    self._cur = (plan, i)
                    i = next(k for k, x in enumerate(steps) if x["step"] == "replan")
            else:
                raise Stop(s.get("why", "step %s" % s["do"]))
            self.pause(s["step"])
            if s["step"] == self.args.until:
                self.say("stopped after %s (--until)" % s["step"])
                break
            i += 1
        return plan


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--move", action="store_true", help="MOVE THE ARM (else show only)")
    ap.add_argument("--place-held", help="the arm stopped carrying an object of this class "
                    "(cup, rpi_case, rdkx5_case): put it into its bin, then home")
    ap.add_argument("--voice", action="store_true",
                    help="wait for voice commands (/voice/command): start, stop, class words")
    ap.add_argument("--loop", action="store_true",
                    help="sort every pickable object of --classes, one after another")
    ap.add_argument("--classes", default="cup,rpi_case,rdkx5_case,ruler,banana",
                    type=lambda t: [x for x in t.split(",") if x])
    ap.add_argument("--yes", action="store_true",
                    help="start the loop without typing go (only for an unattended test)")
    ap.add_argument("--until", help="stop after this step (e.g. look, lift)")
    ap.add_argument("--pause-after", default="", type=lambda t: [x for x in t.split(",") if x],
                    help="steps after which to wait for --go-file")
    ap.add_argument("--go-file", default=os.path.expanduser("~/pick_go"))
    ap.add_argument("--cls", help="pick an object of this class (else the sorter's next one)")
    ap.add_argument("--home", action="store_true", help="only move to the taught home pose")
    ap.add_argument("--up", type=float, help="only move straight up by this many mm")
    ap.add_argument("--tilt-release", type=float,
                    help="holding an object over a bin: tip it, lower this many mm, open, back "
                    "up, tip back, home")
    ap.add_argument("--recover", type=float,
                    help="from a tipped pose: straight up this many mm, back to pointing "
                    "down about the fingertips, then home")
    ap.add_argument("--workcell", default=os.path.join(os.path.dirname(HERE), "config",
                                                       "workcell.json"))
    ap.add_argument("--gripper", type=int, default=3, help="gripper number on the controller")
    ap.add_argument("--activate-gripper", action="store_true",
                    help="voice mode with --move: activate the gripper when it is inactive "
                    "(after power-on), at the start and before each run")
    ap.add_argument("--max-speed-pct", type=float, default=30.0)
    ap.add_argument("--global-pct", type=float,
                    help="the global speed set on the pendant (percent), when the reported "
                    "one does not follow it: the watchdog's speed limit uses the higher")
    ap.add_argument("--max-global-pct", type=float, default=10.0,
                    help="refuse to start if the pendant's global speed (automatic mode) is "
                    "higher (percent)")
    args = ap.parse_args()
    if args.global_pct and args.global_pct > args.max_global_pct:
        ap.error("--global-pct above --max-global-pct")
    if os.path.exists(args.go_file):
        os.remove(args.go_file)
    rclpy.init()
    node = Runner(args)

    def interrupt(signum, frame):
        raise Stop("interrupted")
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    code = 0
    try:
        node.run()
    except Exception as e:                  # Stop, or anything unexpected: stop the arm
        code = 1
        if args.move:
            try:
                node.stop_rpc.StopMotion()
            except Exception:
                pass
        print("STOPPED: %s%s" % ("" if isinstance(e, Stop) else "unexpected error: ", e),
              flush=True)
        if args.move:
            node.event("halted", reason=str(e))
    finally:
        try:
            node.unlock()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
