#!/usr/bin/env python3
"""FR5 bridge, DRY RUN: turns the sorter's next object into pick-and-place
steps and checks them. NOTHING IS SENT TO THE ARM: this file has no motion,
gripper, mode, enable, error-reset or configuration call. The controller is
only asked to compute (inverse / forward kinematics, joint limits) through
ReadOnlyController, which refuses every method not on its read-only list.

In:   /sorter/status   the sorter's next object, its grasp plan, everything in view
      /fr5/state       flange pose, joints, still (fr5_state_node.py)
      /fr5_bridge/lock JSON {"class", "x", "y"} (latched; empty: none): plan for that
                       object (same class, grasp within 40 mm) instead of the sorter's
                       next one, so a pick keeps its object when the view changes;
                       {"class"} alone: the graspable object of that class
Out:  /fr5_bridge/plan JSON: the steps, their checks and the IK check (latched)

A plan is made when the arm rests and the sorter's next object has a grasp,
once per object and rest. Steps and checks: scripts/pick_plan.py. IK check,
with the controller (when FR5_IP is set): every MoveL is sampled every
ik_step_mm / ik_step_deg; each sample needs an IK solution next to the
previous one (GetInverseKinRef), inside the joint soft limits by
joint_margin_deg, with no joint jumping more than max_joint_step_deg between
samples (a wrist flip near a singularity), and |J5| at least min_j5_deg.

At start the IK is checked against the arm itself: forward kinematics of the
current joints must give the flange pose the state stream reports. It runs
only with tool 0 / a zero tool offset active (then the controller's tool pose
is the flange pose).

Parameters: workcell (config/workcell.json), status_topic, arm_topic,
plan_topic, scripts_dir, calib_dir, ik (true), ik_step_mm (20), ik_step_deg (5),
joint_margin_deg (3), max_joint_step_deg (15), min_j5_deg (5).
"""
import json
import math
import os
import signal
import socket
import sys
import time
import xmlrpc.client

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
XMLRPC_PORT = 20003
ARM_MAX_AGE_S = 1.0
HEIGHT_WAIT_S = 3.0     # at a new rest, wait this long for a measured height
SIDE_OFFSETS = (0.0, 45.0, -45.0, 90.0, -90.0, 135.0, -135.0, 180.0, None)  # None: none
TILT_OFFSETS = (0.0, 30.0, -30.0, 60.0, -60.0)
LOOK_TURNS = (0.0, 180.0, 90.0, -90.0)
# the object's turn at a square bin (flat, diagonal, drop): 180 keeps it as it was
# placed, 90 puts a diagonal onto the other diagonal (2026-12-15: a banana's
# 180-190 deg wrist turn to bin B had no IK either way round)
BIN_TURNS = (0.0, 180.0, 90.0, -90.0)


class ReadOnlyController:
    """The controller's XML-RPC interface, limited to calls that only compute
    or read. Anything else raises PermissionError before it is sent."""
    READ_ONLY = frozenset({"GetInverseKin", "GetInverseKinRef", "GetInverseKinHasSolution",
                           "GetForwardKin", "GetJointSoftLimitDeg", "GetGripperConfig"})

    class _Transport(xmlrpc.client.Transport):
        def __init__(self, timeout):
            super().__init__()
            self.timeout = timeout

        def make_connection(self, host):
            c = super().make_connection(host)
            c.timeout = self.timeout
            return c

    def __init__(self, ip, timeout=2.0):
        self.ip = ip
        self._proxy = xmlrpc.client.ServerProxy("http://%s:%d" % (ip, XMLRPC_PORT),
                                                transport=self._Transport(timeout))

    def reachable(self):
        try:
            socket.create_connection((self.ip, XMLRPC_PORT), timeout=1.0).close()
            return True
        except OSError:
            return False

    def call(self, name, *args):
        if name not in self.READ_ONLY:
            raise PermissionError("%s is not a read-only call" % name)
        return getattr(self._proxy, name)(*args)


def rpy_interp(a, b, t):
    """Pose between a and b (fraction t): position linear, rx/ry/rz along the
    shorter way (the flange stays near pointing down)."""
    out = [a[i] + (b[i] - a[i]) * t for i in range(3)]
    for i in range(3, 6):
        d = (b[i] - a[i] + 180.0) % 360.0 - 180.0
        out.append((a[i] + d * t + 180.0) % 360.0 - 180.0)
    return out


IK_DEFAULTS = {"ik_step_mm": 20.0, "ik_step_deg": 5.0, "joint_margin_deg": 3.0,
               "max_joint_step_deg": 15.0, "min_j5_deg": 5.0}


def read_limits(ctl, joints):
    """Joint soft limits [(min, max)] x 6 from the controller: interleaved or all
    minima first, whichever holds the current joints."""
    r = ctl.call("GetJointSoftLimitDeg", 1)
    if r[0] != 0:
        raise RuntimeError("GetJointSoftLimitDeg error %s" % r[0])
    v = [float(x) for x in r[1:13]]
    for lim in ([(v[2 * i], v[2 * i + 1]) for i in range(6)],
                [(v[i], v[i + 6]) for i in range(6)]):
        if all(lo < x < hi for x, (lo, hi) in zip(joints, lim)):
            return lim
    raise RuntimeError("joint soft limits %s do not hold the current joints %s" % (v, joints))


def ik_check(ctl, limits, p, steps, start_pose, start_joints):
    """Samples every MoveL (read-only IK calls); adds "ik" to each and returns
    True if all pass. p: IK_DEFAULTS-like limits."""
    ok = True
    ref, prev = [float(x) for x in start_joints], list(start_pose)
    for s in steps:
        if s["do"] != "MoveL":
            continue
        target = s["flange"]
        dist = math.dist(prev[:3], target[:3])
        ang = max(abs((target[i] - prev[i] + 180.0) % 360.0 - 180.0) for i in range(3, 6))
        n = max(2, math.ceil(dist / p["ik_step_mm"]), math.ceil(ang / p["ik_step_deg"]))
        r = {"samples": n, "max_step_deg": 0.0, "min_j5_deg": 180.0,
             "min_limit_margin_deg": 360.0, "problems": []}
        for k in range(1, n + 1):
            pose = rpy_interp(prev, target, k / n)
            try:
                out = ctl.call("GetInverseKinRef", 0, [float(v) for v in pose], ref)
            except (OSError, xmlrpc.client.Error) as e:
                r["problems"].append("IK call failed: %s" % e)
                break
            if out[0] != 0:
                r["problems"].append("no IK solution at sample %d/%d (error %s)" % (k, n,
                                                                                   out[0]))
                break
            j = [float(v) for v in out[1:7]]
            r["max_step_deg"] = max(r["max_step_deg"],
                                    max(abs(a - b) for a, b in zip(j, ref)))
            r["min_j5_deg"] = min(r["min_j5_deg"], abs(j[4]))
            r["min_limit_margin_deg"] = min(r["min_limit_margin_deg"], min(
                min(v - lo, hi - v) for v, (lo, hi) in zip(j, limits)))
            ref = j
        if not r["problems"]:
            if r["min_limit_margin_deg"] < p["joint_margin_deg"]:
                r["problems"].append("a joint within %.1f deg of its soft limit"
                                     % r["min_limit_margin_deg"])
            if r["max_step_deg"] > p["max_joint_step_deg"]:
                r["problems"].append("a joint jumps %.0f deg between samples (wrist flip?)"
                                     % r["max_step_deg"])
            if r["min_j5_deg"] < p["min_j5_deg"]:
                r["problems"].append("J5 at %.1f deg (wrist singularity)" % r["min_j5_deg"])
        r["joints_deg"] = ref            # full precision: MoveL gets these
        for k in ("max_step_deg", "min_j5_deg", "min_limit_margin_deg"):
            r[k] = round(r[k], 1)
        s["ik"] = r
        ok &= not r["problems"]
        if r["problems"]:
            break                 # the rest would start from a wrong reference
        prev = target
    return bool(ok)


class Bridge(Node):
    def __init__(self):
        super().__init__("fr5_bridge")
        for name, default in (("workcell", os.path.join(os.path.dirname(HERE), "config",
                                                        "workcell.json")),
                              ("status_topic", "/sorter/status"), ("arm_topic", "/fr5/state"),
                              ("plan_topic", "/fr5_bridge/plan"),
                              ("scripts_dir", os.path.join(os.path.dirname(HERE), "scripts")),
                              ("calib_dir", os.path.join(os.path.dirname(HERE), "config")),
                              ("ik", True), ("ik_step_mm", 20.0), ("ik_step_deg", 5.0),
                              ("joint_margin_deg", 3.0), ("max_joint_step_deg", 15.0),
                              ("min_j5_deg", 5.0)):
            self.declare_parameter(name, default)
        self.p = {n: self.get_parameter(n).value for n in (
            "ik_step_mm", "ik_step_deg", "joint_margin_deg", "max_joint_step_deg", "min_j5_deg")}
        log = self.get_logger()
        sys.path.insert(0, self.get_parameter("scripts_dir").value)
        import pick_plan
        from camera_model import CameraModel
        self.pp = pick_plan
        self.cell_path, self.cell_mtime = self.get_parameter("workcell").value, None
        self.X = CameraModel(self.get_parameter("calib_dir").value).X
        log.info("DRY RUN: plans and checks only, nothing is sent to the arm")
        self.load_cell()

        self.ctl, self.limits, self.ik_ok = None, None, None
        self.ik_key = None     # (tool, work object) the IK self-check was made with
        ip = os.environ.get("FR5_IP")
        if self.get_parameter("ik").value and ip:
            self.ctl = ReadOnlyController(ip)
        else:
            log.warning("no IK check (FR5_IP not set or ik:=false): reach and joint limits "
                        "are not checked")
        self.arm, self.arm_t, self.last_key, self.lock = None, None, None, None
        self.pub = self.create_publisher(String, self.get_parameter("plan_topic").value,
                                         QoSProfile(depth=1,
                                                    durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, self.get_parameter("arm_topic").value, self.on_arm, 10)
        self.create_subscription(String, self.get_parameter("status_topic").value,
                                 self.on_status, 10)
        self.create_subscription(String, "/fr5_bridge/lock", self.on_lock, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def load_cell(self):
        """(Re)reads the workcell file when it changed (poses taught while this
        node runs); True if it did."""
        path = self.cell_path
        mtime = os.path.getmtime(path) if os.path.exists(path) else 0.0
        if mtime == self.cell_mtime:
            return False
        self.cell = self.pp.load_cell(path if mtime else None)
        self.cell_mtime = mtime
        taught = [k for k, v in self.cell["bins"].items() if v]
        self.get_logger().info("workcell %s: bins taught: %s; home %s; speeds %s %%, limit "
                               "%.0f %%" % (path if mtime else "(defaults)",
                                            ", ".join(taught) or "none",
                                            "taught" if self.cell.get("home") else "not taught",
                                            self.cell["speed_pct"], self.cell["max_speed_pct"]))
        return True

    # --- controller (read-only) -------------------------------------------
    def controller_ready(self):
        """Joint limits, gripper configuration and the FK check, once per active tool
        and work object."""
        if self.ctl is None:
            return False
        # check again when the pendant's active tool or work object changes (2026-12-17:
        # started with tool 19 / work object 19, then switched to 1 / 1, and the bridge
        # kept "no IK check" until restarted)
        key = ((self.arm or {}).get("tool"), (self.arm or {}).get("wobj"))
        if key != self.ik_key:
            self.ik_ok, self.ik_key = None, key
        if self.ik_ok is not None:
            return self.ik_ok
        log = self.get_logger()
        if not self.ctl.reachable():
            log.error("controller not reachable for the IK check (route: scripts/arm_route.sh)",
                      throttle_duration_sec=30.0)
            return False
        a = self.arm
        if a["tool"] != 0 and any(abs(v) > 1e-3 for v in a.get("tool_offset", [1.0])):
            log.error("tool %d with a non-zero offset is active: the IK would not be the "
                      "flange's; no IK check" % a["tool"])
            self.ik_ok = False
            return False
        try:
            self.limits = read_limits(self.ctl, a["joints_deg"])
            r = self.ctl.call("GetForwardKin", [float(x) for x in a["joints_deg"]])
            if r[0] != 0:
                raise RuntimeError("GetForwardKin error %s" % r[0])
            fk = [float(x) for x in r[1:7]]
            d = math.dist(fk[:3], a["flange_pose"][:3])
            g = self.ctl.call("GetGripperConfig")
        except (OSError, RuntimeError, xmlrpc.client.Error) as e:
            log.error("IK check unavailable: %s (the controller answers XML-RPC queries "
                      "only without an active error)" % e, throttle_duration_sec=30.0)
            return False
        log.info("controller: joint soft limits %s deg; FK of the current joints is %.2f mm "
                 "from the reported flange pose; gripper config %s" % (
                     ", ".join("[%.0f, %.0f]" % l for l in self.limits), d, g))
        self.ik_ok = d < 1.0
        if not self.ik_ok:
            log.error("FK and the reported flange pose differ by %.1f mm: frames do not match, "
                      "no IK check" % d)
        return self.ik_ok

    def ik_check(self, steps, start_pose, start_joints):
        return ik_check(self.ctl, self.limits, self.p, steps, start_pose, start_joints)

    # --- ROS ---------------------------------------------------------------
    def on_arm(self, msg):
        self.arm, self.arm_t = json.loads(msg.data), time.monotonic()

    def on_lock(self, msg):
        self.lock = json.loads(msg.data) if msg.data.strip() else None
        self.last_key = None
        self.get_logger().info("locked on %s" % self.lock if self.lock else "lock cleared")

    def locked_object(self, st):
        """The graspable object of the lock's class whose grasp is nearest the
        lock's point, within 40 mm; None if there is none."""
        best, best_d = None, 40.0
        for o in st.get("objects", []):
            g = o.get("grasp")
            if o.get("class") != self.lock["class"] or not g or not o.get("base_mm"):
                continue
            if "x" not in self.lock:
                if st.get("next") and st["next"].get("id") == o["id"]:
                    return o                  # the sorter's choice if it is of this class
                best = best or o
                continue
            d = math.hypot(g["x"] - self.lock["x"], g["y"] - self.lock["y"])
            if d < best_d:
                best, best_d = o, d
        return best

    def on_status(self, msg):
        st = json.loads(msg.data)
        a = self.arm
        if (a is None or time.monotonic() - self.arm_t > ARM_MAX_AGE_S or not a.get("fresh")
                or not a.get("still")):
            return
        nxt = self.locked_object(st) if self.lock else st.get("next")
        if not nxt or not nxt.get("grasp") or not nxt.get("base_mm"):
            if self.lock:
                # what the sorter sees near the lock, and why it is not graspable
                near = ["%s #%s at x %.0f y %.0f: %s" % (
                    o.get("class"), o.get("id"), o["base_mm"]["x"], o["base_mm"]["y"],
                    ", ".join(o.get("why_not") or []) or "graspable")
                    for o in st.get("objects", []) if o.get("base_mm") and "x" in self.lock
                    and math.hypot(o["base_mm"]["x"] - self.lock["x"],
                                   o["base_mm"]["y"] - self.lock["y"]) < 80.0]
                self.get_logger().warning("locked object (%s) has no grasp in this view; "
                                          "near it: %s" % (self.lock, "; ".join(near) or "none"),
                                          throttle_duration_sec=5.0)
            return
        # the sorter measures an object's height once it has a second view, a moment
        # after the arm comes to rest: wait for it up to HEIGHT_WAIT_S, plan again
        # when it arrives
        hsrc = (nxt.get("height") or {}).get("src")
        age = (a.get("stamp_ns", 0) - (a.get("still_since_ns") or 0)) / 1e9
        if hsrc != "measured" and age < HEIGHT_WAIT_S:
            return
        key = (nxt["id"], nxt["class"], a.get("still_since_ns"), hsrc)
        if self.load_cell():
            self.last_key = None              # plan again with the new poses
        if key == self.last_key:
            return
        self.last_key = key
        cell_info = st.get("cell") or {}
        table_z = cell_info.get("table_z_mm")
        g = nxt["grasp"]
        tcp = g["flange"][2] - g["z"]
        if table_z is None:
            self.get_logger().error("the sorter's status has no table height (old sorter?)",
                                    throttle_duration_sec=30.0)
            return
        start = [float(v) for v in a["flange_pose"]]
        steps, info, ok, ik, tried = self.plan_variants(nxt, g, st, table_z, tcp, start, a)
        info["variants_tried"] = tried
        plan = {"dry_run": True, "object": {"id": nxt["id"], "class": nxt["class"],
                                            "bin": nxt["bin"], "height": nxt.get("height")},
                "grasp": g, "still_since_ns": a.get("still_since_ns"), "locked": bool(self.lock),
                "gripper_now": a.get("gripper"),
                "checks_ok": ok, "ik_ok": ik, "ok": bool(ok and ik), "info": info,
                "tcp_length_mm": tcp, "table_z_mm": table_z, "start": start, "steps": steps}
        self.pub.publish(String(data=json.dumps(plan)))
        self.log_plan(plan)

    def plan_variants(self, nxt, g, st, table_z, tcp, start, a):
        """Steps for the object; when the controller's IK refuses one of the moves,
        the free choices that move depends on are varied, one at a time:
          side view                  its direction round the object (SIDE_OFFSETS;
                                     last: no side view, the height then stays the
                                     class height)
          look                       the look pose's wrist turned (LOOK_TURNS: it only
                                     needs the camera above the object), then as below
          above .. lift              the other wrist turn of the same grasp (the
                                     grasp planner's rz_alt: the jaws are symmetric,
                                     and it checked the camera stays clear)
          to bin, lower, up, home    the object turned 180, 90, -90 deg at the bin
                                     (BIN_TURNS; flat or on a diagonal of the square
                                     bin: each fits; for "home" it may leave the wrist
                                     nearer the home pose's turn);
                                     also when a check (work-cell box) fails there;
                                     still refused: the other wrist turn for the
                                     whole pick (and the bin turn again)
          tilt / untilt              the hanging end's direction (TILT_OFFSETS)
        Returns (steps, info, checks ok, IK ok, variants tried)."""
        ready = self.controller_ready()
        side_i = tilt_i = look_i = bin_i = 0
        grasp, flipped = g, False
        tried = []
        for _ in range(32):
            bin_turn = BIN_TURNS[bin_i]
            v = {"side": SIDE_OFFSETS[side_i], "tilt": TILT_OFFSETS[tilt_i],
                 "look_turn": LOOK_TURNS[look_i], "rz": grasp["rz_deg"], "bin_turn": bin_turn}
            tried.append(v)
            steps, info = self.pp.sequence(nxt, grasp, st.get("objects", []), self.cell,
                                           table_z, tcp, start, self.X,
                                           tilt_dir_offset=v["tilt"], side_dir_offset=v["side"],
                                           bin_turn=bin_turn, look_turn=v["look_turn"])
            ok = self.pp.check(steps, info, self.cell, table_z)
            # a failed check at the bin (e.g. a mug held by its handle, centred over a
            # bin near the work-cell box's edge, puts the fingertips outside the box):
            # the object turned 180 deg there first
            bad_check = next((s_["step"] for s_ in steps if s_.get("problems")), "")
            if not ok and bad_check in ("to bin", "lower", "up") and \
                    bin_i + 1 < len(BIN_TURNS) and \
                    (info.get("placement") or {}).get("mode") in ("flat", "diagonal", "drop"):
                bin_i += 1
                continue
            if not ready:
                return steps, info, ok, None, tried
            ik = self.ik_check(steps, start, a["joints_deg"])
            if ik and ok:
                return steps, info, ok, ik, tried
            if ik:                                  # checks failed elsewhere: no variant
                return steps, info, ok, ik, tried
            bad = next((s_["step"] for s_ in steps if (s_.get("ik") or {}).get("problems")), "")
            if bad == "side view" and side_i + 1 < len(SIDE_OFFSETS):
                side_i += 1
            elif bad == "look" and look_i + 1 < len(LOOK_TURNS):
                look_i, side_i = look_i + 1, 0
            elif bad in ("look", "above", "down", "lift") and not flipped and \
                    grasp.get("rz_alt") is not None:
                rz2 = grasp["rz_alt"]
                grasp = dict(grasp, rz_deg=rz2, rz_alt=grasp["rz_deg"],
                             flange=grasp["flange"][:5] + [rz2] if grasp.get("flange") else None)
                flipped, side_i, look_i = True, 0, 0
            elif bad in ("to bin", "lower", "up", "home") and bin_i + 1 < len(BIN_TURNS) and \
                    (info.get("placement") or {}).get("mode") in ("flat", "diagonal", "drop"):
                bin_i += 1
            elif bad in ("to bin", "lower", "up", "home") and not flipped and \
                    grasp.get("rz_alt") is not None:
                # still refused with the object turned at the bin: the other wrist turn
                # for the whole pick, then the bin turn again if needed
                rz2 = grasp["rz_alt"]
                grasp = dict(grasp, rz_deg=rz2, rz_alt=grasp["rz_deg"],
                             flange=grasp["flange"][:5] + [rz2] if grasp.get("flange") else None)
                flipped, side_i, look_i, bin_i = True, 0, 0, 0
            elif bad.startswith(("tilt", "untilt")) and tilt_i + 1 < len(TILT_OFFSETS):
                tilt_i += 1
            else:
                return steps, info, ok, ik, tried
        return steps, info, ok, ik, tried

    def log_plan(self, plan):
        o = plan["object"]
        h = o.get("height") or {}
        tried = (plan.get("info") or {}).get("variants_tried") or []
        rows = ["plan for %s #%d -> bin %s (height %s mm, %s%s) (DRY RUN, nothing sent): %s" % (
            o["class"], o["id"], o["bin"], h.get("mm"), h.get("src"),
            "; IK alternatives tried: %d, used %s" % (len(tried), tried[-1]) if len(tried) > 1
            else "",
            "all checks pass" if plan["ok"] else "NOT OK" + (
                "" if plan["ik_ok"] is not None else " (no IK check)"))]
        for i, s in enumerate(plan["steps"], 1):
            if s["do"] == "MoveL":
                f = s["flange"]
                ik = s.get("ik")
                ikt = ("" if ik is None else " | IK %s, J5 %.0f, step %.0f deg, limit margin "
                       "%.0f deg" % ("ok" if not ik["problems"] else "; ".join(ik["problems"]),
                                     ik["min_j5_deg"], ik["max_step_deg"],
                                     ik["min_limit_margin_deg"]))
                rows.append("%2d %-8s MoveL x %7.1f y %7.1f z %6.1f rz %6.1f | tips %6.1f | "
                            "%2.0f %%%s%s" % (i, s["step"], f[0], f[1], f[2], f[5], s["tip_z"],
                                             s["speed_pct"], ikt, "".join(
                                                 " | " + p for p in s["problems"])))
            elif s["do"] == "gripper":
                g = s["gripper"]
                rows.append("%2d %-8s MoveGripper(%d, pos %d %%, speed %d %%, force %d %%) | %s | "
                            "expect: %s" % (i, s["step"], g["index"], g["pos_pct"], g["speed_pct"],
                                            g["force_pct"], s["why"], g["expect"]))
            else:
                rows.append("%2d %-8s %-6s %s%s" % (i, s["step"], s["do"], s["why"], "".join(
                    " | " + p for p in s.get("problems", []) if p != s["why"])))
        self.get_logger().info("\n".join(rows))


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    rclpy.init()
    node = Bridge()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
