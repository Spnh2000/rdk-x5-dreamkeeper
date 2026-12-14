#!/usr/bin/env python3
"""Pick-and-place steps for one object, for the DRY RUN of the arm bridge:
flange poses, speeds and gripper steps from the sorter's grasp plan, and the
checks every step has to pass before the arm may move. Pure geometry; nothing
here talks to the arm (ros/fr5_bridge_node.py adds the controller's IK check).

Steps (flange pointing straight down, rx 180, ry 0):
  rise     straight up to travel height, if the arm starts lower
  look     camera straight above the object, look_camera_height_mm above the
           table (the calibrated height): a closer, centred view
  replan   wait until the arm rests and the sorter has planned the same object
           again from there; the steps below use that plan
  open     gripper open
  above    fingertips approach_mm above the grasp point (or higher: travel
           height), wrist at the grasp's rz
  down     straight down to the grasp point, slowly
  close    gripper close
  lift     straight up to carry height
  to bin   sideways to the bin at carry height
  lower    straight down to the taught release pose (not when tipped: let go at the
           tilt height)
  release  gripper open
  up       straight up to carry height
  home     back to the home pose (taught) or the starting view

Heights for sideways moves: the empty fingertips clear the tallest object by
clearance_mm (travel height); a carried object hangs below the fingertips by
its grasp depth above the table (plus extra_hang_mm for a banana held at the
stalk, which may swing down) and clears the other objects by clearance_mm
(carry height). Straight-down moves only enter the column the grasp planner
checked.

Checks per step: flange inside the workspace box, fingertips at least
min_tip_above_table_mm above the table, speed at most max_speed_pct (100 % is
about 480 mm/s on this FR5; the collaborative limit 250 mm/s is about 50 %),
sideways moves at travel / carry height, bins taught.

    python3 pick_plan.py        # self-test
"""
import copy
import json
import math

import numpy as np

CELL = {
    "look_camera_height_mm": 333.0,
    "clearance_mm": 40.0,
    "extra_hang_mm": {"banana": 180.0, "cup": 60.0},   # banana by the stalk, mug by the
                                                        # handle: may swing / tilt down
    # square bins, inside side bin_inner_mm, sides along bin_yaw_deg: an object
    # longer than the side (less bin_margin_mm) is turned onto the diagonal; longer
    # than the diagonal (or a banana), it is tipped in hanging (see placement)
    "bin_inner_mm": 120.0, "bin_yaw_deg": 0.0, "bin_margin_mm": 15.0,
    "tilt_deg": 90.0, "tilt_step_deg": 10.0, "gripper_half_mm": 25.0, "bin_clear_mm": 15.0,
    # "drop": centred over the bin and turned onto its diagonal, straight down
    # drop_lower_mm from the approach height, open (operator's choice for the banana,
    # 2026-12-14: not tipped like the ruler)
    "placement_mode": {"banana": "drop"}, "drop_lower_mm": {"banana": 50.0},
    "carry_speed_pct": {"banana": {"lift": 10.0, "travel": 10.0, "bin": 10.0}},
    "speed_pct": {"travel": 20.0, "approach": 10.0, "grasp": 5.0, "lift": 10.0, "bin": 10.0},
    "max_speed_pct": 30.0,
    "workspace": {"x_mm": [-750.0, -100.0], "y_mm": [-450.0, 450.0],
                  "flange_z_mm": [120.0, 600.0]},
    "min_tip_above_table_mm": 5.0,
    # height measurement needs two views far enough apart (ros/sorter_node.py): if
    # the start view and the look view are closer, a side view first
    "min_view_baseline_mm": 80.0, "side_view_mm": 120.0, "side_view_dwell_s": 2.0,
    "bin_wall_top_mm": None,      # tallest bin wall above the table; None: not known
    "home": None,
    "bins": {"A": None, "B": None, "C": None, "D": None},
    # the Jodell gripper, driven by the controller (SDK MoveGripper: position,
    # speed and force in percent), number 3 on the controller (GetGripperConfig;
    # also the first gripper test). 0 % = OPEN (40 mm), 100 % = CLOSED, as on a
    # Robotiq gripper (2026-12-14: a "100 %" sent as "open" left the fingers
    # closed). Done flag 3 = at the position with nothing between the fingers,
    # 2 = stopped on an object while closing
    "gripper": {"index": 3, "open_pct": 0, "close_pct": 100, "speed_pct": 50,
                "force_pct": {"default": 50, "banana": 30}, "max_time_ms": 3000,
                "holding_flag": 2},
}
DOWN_RX, DOWN_RY = 180.0, 0.0


def wrap(a):
    """Angle in degrees to [-180, 180)."""
    return (a + 180.0) % 360.0 - 180.0


def load_cell(path=None):
    """CELL with the values of a workcell JSON file on top (keys starting with
    '_' are comments)."""
    cell = copy.deepcopy(CELL)
    if path:
        with open(path) as f:
            user = json.load(f)
        for k, v in user.items():
            if k.startswith("_"):
                continue
            if isinstance(v, dict) and isinstance(cell.get(k), dict):
                cell[k].update(v)
            else:
                cell[k] = v
    return cell


def R_down(rz):
    """Rotation of the flange pointing down at rz (FR5 RPY: Rz(rz) Ry(0) Rx(180))."""
    c, s = math.cos(math.radians(rz)), math.sin(math.radians(rz))
    return np.array([[c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]])


def rot(axis, deg):
    """Rotation by deg about axis (Rodrigues)."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])
    t = math.radians(deg)
    return np.eye(3) + math.sin(t) * K + (1.0 - math.cos(t)) * (K @ K)


def rpy(R):
    """FR5 rx, ry, rz (deg) of R = Rz(rz) Ry(ry) Rx(rx)."""
    return (math.degrees(math.atan2(R[2, 1], R[2, 2])),
            math.degrees(math.asin(max(-1.0, min(1.0, -R[2, 0])))),
            math.degrees(math.atan2(R[1, 0], R[0, 0])))


def placement(grasp, cell, X, bin_xy, dir_offset=0.0, cls=None):
    """How the object goes into a square bin. "flat": as it is held; "diagonal":
    the wrist turns its long axis onto the bin's diagonal; "tilt": tipped 90 deg
    about the jaw axis so it hangs into the bin, the hanging end toward the
    robot (the horizontal gripper then lies over the bin's robot-side wall) and
    the camera above the flange (it sits across the jaws: the end on the
    camera's side goes up). dir_offset turns the hanging end's direction away
    from the robot's by that many degrees (the bridge tries others when the
    controller's IK refuses one). A banana goes body-down, so it needs the camera on
    the other side of the jaws. Returns a dict with mode, rz (at the bin) and
    why; "none" if it does not fit."""
    obj = grasp.get("obj") or {}
    L = float(obj.get("length_mm", 0.0))
    side, margin = cell.get("bin_inner_mm"), cell["bin_margin_mm"]
    rz = float(grasp["rz_deg"])
    if (cell.get("placement_mode") or {}).get(cls) == "drop":
        a = obj.get("axis_deg", 0.0)
        d = min((((cell["bin_yaw_deg"] + k - a) + 90.0) % 180.0 - 90.0 for k in (45.0, 135.0)),
                key=abs) if side else 0.0
        return {"mode": "drop", "rz": wrap(rz + d),
                "lower_mm": float((cell.get("drop_lower_mm") or {}).get(cls, 50.0)),
                "why": "%.0f mm long: centred over the bin, turned onto its diagonal, let go "
                       "after going straight down" % L}
    if not side or L <= side - margin:
        return {"mode": "flat", "rz": rz, "why": "%.0f mm long, fits the %.0f mm bin" % (L, side or 0)}
    diag = side * math.sqrt(2.0)
    jaw = math.radians(grasp["jaw_deg"])
    j = np.array([math.cos(jaw), math.sin(jaw)])
    perp = np.array([-j[1], j[0]])                       # across the jaws, horizontal
    cam = (R_down(rz) @ X[:3, 3])[:2]
    cam_side = 1.0 if cam @ perp > 0 else -1.0           # the camera's side of the jaws
    if grasp.get("rule") == "stem" or L > diag - margin:
        if obj.get("body_off_mm", 0.0) < 15.0:          # symmetric: any end down
            down = -cam_side
        else:                                            # banana: the body end down
            b = math.radians(obj["body_dir_deg"])
            down = 1.0 if np.array([math.cos(b), math.sin(b)]) @ perp > 0 else -1.0
            if down == cam_side:
                down = None
        if down is not None:
            u = down * perp
            want = math.atan2(-bin_xy[1], -bin_xy[0]) + math.radians(dir_offset)
            d = wrap(math.degrees(want - math.atan2(u[1], u[0])))
            return {"mode": "tilt", "rz": wrap(rz + d), "jaw_deg": grasp["jaw_deg"] + d,
                    "down_deg": wrap(math.degrees(math.atan2(u[1], u[0])) + d),
                    "reach_mm": float(obj.get("reach_mm", L)),
                    "why": "%.0f mm long: tipped in hanging" % L}
    if L <= diag - margin:
        a = obj.get("axis_deg", 0.0)
        d = min((((cell["bin_yaw_deg"] + k - a) + 90.0) % 180.0 - 90.0 for k in (45.0, 135.0)),
                key=abs)
        return {"mode": "diagonal", "rz": wrap(rz + d),
                "why": "%.0f mm long: turned onto the bin's diagonal (%.0f mm)" % (L, diag)}
    return {"mode": "none", "rz": rz,
            "why": "%.0f mm long: longer than the bin's diagonal (%.0f mm), and it cannot be "
                   "tipped in (the camera is on the side that would go down)" % (L, diag)}


def Rrpy(rx, ry, rz):
    """FR5 R = Rz(rz) Ry(ry) Rx(rx) (deg)."""
    cx, sx = math.cos(math.radians(rx)), math.sin(math.radians(rx))
    cy, sy = math.cos(math.radians(ry)), math.sin(math.radians(ry))
    cz, sz = math.cos(math.radians(rz)), math.sin(math.radians(rz))
    return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
            @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
            @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))


def unit2(deg):
    return np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])


def look_pose(xy, z, rz, X, cam_height):
    """Flange pose pointing down at rz that puts the point (xy, z) on the
    camera's optical axis, with the camera cam_height above z. X: camera pose
    in the flange frame (4x4)."""
    R = R_down(rz)
    d = R @ X[:3, 2]                       # optical axis in the base frame
    if d[2] > -0.5:
        raise ValueError("camera does not look down")
    t = cam_height / -d[2]
    cam = np.array([xy[0], xy[1], z]) - t * d
    f = cam - R @ X[:3, 3]
    return [float(f[0]), float(f[1]), float(f[2]), DOWN_RX, DOWN_RY, float(wrap(rz))]


def sequence(target, grasp, objects, cell, table_z, tcp, start, X, tilt_dir_offset=0.0,
             side_dir_offset=0.0, bin_turn=0.0, look_turn=0.0):
    """The steps for one object. target: the sorter's object (class, bin, id,
    base_mm); grasp: its grasp plan; objects: everything in view; start: the
    flange pose now; X: camera pose in the flange frame. Returns (steps, info)."""
    tops = {o["id"]: o["base_mm"]["z_top"] for o in objects if o.get("base_mm")}
    tops[target["id"]] = target["base_mm"]["z_top"]
    top_all = max(tops.values())
    top_others = max((z for i, z in tops.items() if i != target["id"]), default=table_z)
    clear = cell["clearance_mm"]
    sp = cell["speed_pct"]
    # carried moves (lift, to bin, lower, tilt) slower for some classes (operator
    # 2026-12-14: at 20 % the banana twisted out of the fingers when lifted)
    spc = dict(sp, **{k: min(v, sp.get(k, v)) for k, v in
                      ((cell.get("carry_speed_pct") or {}).get(target["class"]) or {}).items()})
    rz = float(grasp["rz_deg"])
    hang = grasp["z"] - table_z + cell["extra_hang_mm"].get(target["class"], 0.0)
    tip_travel = max(grasp["approach_z"], top_all + clear)
    tip_carry = max(tip_travel, top_others + clear + hang)
    info = {"tip_travel_z": tip_travel, "tip_carry_z": tip_carry, "hang_mm": hang,
            "top_all_z": top_all, "top_others_z": top_others}
    steps = []
    carrying = False

    def move(name, x, y, tip_z, rz_, speed, why, rx=DOWN_RX, ry=DOWN_RY):
        steps.append({"step": name, "do": "MoveL", "speed_pct": speed, "carry": carrying,
                      "flange": [float(x), float(y), float(tip_z + tcp), rx, ry, float(wrap(rz_))],
                      "tip": [float(x), float(y), float(tip_z)], "tip_z": float(tip_z),
                      "why": why})

    def move_R(name, tip, R, speed, why):
        """MoveL with any orientation R: the flange so the fingertips are at tip."""
        f = np.asarray(tip, float) - R @ [0.0, 0.0, tcp]
        steps.append({"step": name, "do": "MoveL", "speed_pct": speed, "carry": carrying,
                      "flange": [float(v) for v in f] + [float(v) for v in rpy(R)],
                      "tip": [float(v) for v in tip], "tip_z": float(tip[2]), "why": why})

    def other(name, do, why, **kw):
        steps.append(dict({"step": name, "do": do, "why": why}, **kw))

    sx, sy, sz = start[:3]
    if sz - tcp < tip_travel - 1e-6:
        move("rise", sx, sy, tip_travel, start[5], sp["travel"],
             "straight up to travel height first", rx=start[3], ry=start[4])
    # the look pose only needs the camera above the object: its wrist may face any way
    # (look_turn; the wrist turns back to the grasp's rz on the way to "above")
    rz_look = wrap(rz + look_turn)
    look = look_pose(grasp_xy(grasp), table_z, rz_look, X, cell["look_camera_height_mm"])
    cam_start = np.asarray(start[:3], float) + Rrpy(*start[3:6]) @ X[:3, 3]
    cam_look = np.asarray(look[:3], float) + R_down(rz_look) @ X[:3, 3]
    gxy = np.asarray(grasp_xy(grasp), float)
    if side_dir_offset is not None and \
            math.hypot(*(cam_look - cam_start)[:2]) < cell["min_view_baseline_mm"]:
        away = gxy - cam_start[:2]
        away = away / np.linalg.norm(away) if np.linalg.norm(away) > 1.0 else np.array([1.0, 0.0])
        away = unit2(math.degrees(math.atan2(away[1], away[0])) + side_dir_offset)
        side = look_pose(gxy + cell["side_view_mm"] * away, table_z, rz_look, X,
                         cell["look_camera_height_mm"])
        move("side view", side[0], side[1], side[2] - tcp, rz_look, sp["travel"],
             "camera %.0f mm beside the object: a second view for its height (the start view "
             "is only %.0f mm from the look view)" % (cell["side_view_mm"],
                                                      math.hypot(*(cam_look - cam_start)[:2])))
        other("dwell", "wait", "let the sorter see the objects from here", seconds=
              cell["side_view_dwell_s"])
    move("look", look[0], look[1], look[2] - tcp, rz_look, sp["travel"],
         "camera %.0f mm above the table, straight above the object"
         % cell["look_camera_height_mm"])
    other("replan", "wait", "arm at rest; the sorter plans the same object again (same class, "
          "within 30 mm); the steps below use that plan")
    gr = cell["gripper"]
    force = gr["force_pct"].get(target["class"], gr["force_pct"]["default"])

    def grip(name, pct, why, expect):
        other(name, "gripper", why, gripper={"index": gr["index"], "pos_pct": pct,
                                             "speed_pct": gr["speed_pct"], "force_pct": force,
                                             "max_time_ms": gr["max_time_ms"],
                                             "expect": expect})

    grip("open", gr["open_pct"], "open %.0f mm" % grasp["open_mm"], "open, no fault")
    move("above", grasp["x"], grasp["y"], tip_travel, rz, sp["travel"],
         "fingertips %.0f mm above the grasp point" % (tip_travel - grasp["z"]))
    move("down", grasp["x"], grasp["y"], grasp["z"], rz, sp["grasp"],
         "straight down into the column the grasp planner checked")
    grip("close", gr["close_pct"], "close on the %s" % target["class"],
         "done flag %d (holding); 3 = missed: open, back up, stop" % gr["holding_flag"])
    carrying = True
    b = cell["bins"].get(target["bin"])
    wall = cell.get("bin_wall_top_mm")
    if b:
        bf = b["flange"]
        # the bins are not seen by the camera: the carried object goes over them
        # with its lowest point clearance_mm above the walls, and the fingertips at
        # least at the taught release height; lifted straight up to that height
        # first, so the sideways move is level
        wall_z = table_z + (wall if wall is not None else 0.0)
        tip_bin = max(tip_carry, bf[2] - tcp, wall_z + clear + hang)
        pl = placement(grasp, cell, X, bf[:2], tilt_dir_offset, target["class"])
        info["placement"] = pl
        if pl["mode"] in ("flat", "diagonal", "drop") and bin_turn:
            pl = dict(pl, rz=wrap(pl["rz"] + bin_turn),
                      why=pl["why"] + "; turned %.0f deg at the bin" % bin_turn)
            info["placement"] = pl
        rzb = pl["rz"]
        if pl["mode"] == "tilt":
            # tipped high enough that the swinging object clears the walls, and let go
            # there: on 2026-12-14 lowering the tipped gripper 103 mm brought the arm's
            # wrist links (not checked here) down onto the table and the objects beside
            # the bin, and the controller stopped it (collision, error 5/1)
            tip_bin = max(tip_bin, wall_z + clear + pl["reach_mm"])
            info["tip_release_z"] = tip_bin
        info["tip_bin_z"] = tip_bin
        move("lift", grasp["x"], grasp["y"], tip_bin, rz, spc["lift"],
             "carried object (%.0f mm below the fingertips) clears the other objects and "
             "the bin walls by %.0f mm" % (hang, clear))
        # flat / diagonal: the OBJECT's centre over the bin's, not the fingertips (a
        # mug held by its handle hangs ~50 mm to the side): the grasp point's offset
        # from the object's centre, turned with the wrist; tipped: it hangs below the
        # fingertips, which go over the centre
        bx, by = bf[0], bf[1]
        if pl["mode"] != "tilt":
            o_ = grasp.get("obj") or {}
            a_ = math.radians(o_.get("body_dir_deg", 0.0) + (rzb - rz))
            bx -= o_.get("body_off_mm", 0.0) * math.cos(a_)
            by -= o_.get("body_off_mm", 0.0) * math.sin(a_)
        info["drop_xy"] = [bx, by]
        move("to bin", bx, by, tip_bin, rzb, spc["travel"], "over bin %s%s" % (
            target["bin"], "" if pl["mode"] == "flat" else "; %s" % pl["why"]))
        if pl["mode"] == "tilt":
            R0 = R_down(rzb)
            j = np.array([math.cos(math.radians(pl["jaw_deg"])),
                          math.sin(math.radians(pl["jaw_deg"])), 0.0])
            u = np.array([math.cos(math.radians(pl["down_deg"])),
                          math.sin(math.radians(pl["down_deg"])), 0.0])
            phi = max((cell["tilt_deg"], -cell["tilt_deg"]),
                      key=lambda a: -(rot(j, a) @ u)[2])          # u goes down
            n = max(1, math.ceil(cell["tilt_deg"] / cell["tilt_step_deg"]))
            P = np.array([bf[0], bf[1], tip_bin])
            Rs = [rot(j, phi * k / n) @ R0 for k in range(n + 1)]
            for k in range(1, n + 1):
                move_R("tilt %d/%d" % (k, n), P, Rs[k], spc["bin"],
                       "tipping %.0f deg about the jaw axis, fingertips held" % (phi * k / n))
            Rn = Rs[-1]
            f_n = P - Rn @ [0.0, 0.0, tcp]
            cam_up = (Rn @ X[:3, 3])[2]
            info["tilt"] = {"phi_deg": phi, "camera_above_flange_mm": float(cam_up),
                            "flange_offset_mm": [float(v) for v in (f_n - P)]}
            grip("release", gr["open_pct"], "open %.0f mm: it drops %.0f mm into the bin, end "
                 "first" % (grasp["open_mm"], tip_bin - pl["reach_mm"] - table_z),
                 "open, no fault")
            carrying = False
            for k in range(n - 1, -1, -1):
                move_R("untilt %d/%d" % (n - k, n), P, Rs[k], sp["bin"],
                       "tipping back, %.0f deg" % (phi * k / n))
        elif pl["mode"] == "drop":
            move("lower", bx, by, tip_bin - pl["lower_mm"], rzb, spc["bin"],
                 "straight down %.0f mm" % pl["lower_mm"])
            grip("release", gr["open_pct"], "open %.0f mm" % grasp["open_mm"], "open, no fault")
            carrying = False
            move("up", bx, by, tip_bin, rzb, sp["bin"], "straight up")
        else:
            lower = bf[2] - tcp < tip_bin - 1e-6
            if lower:
                move("lower", bx, by, bf[2] - tcp, rzb, spc["bin"],
                     "to the taught release height, the object centred over the bin")
            grip("release", gr["open_pct"], "open %.0f mm" % grasp["open_mm"], "open, no fault")
            carrying = False
            if lower:
                move("up", bx, by, tip_bin, rzb, sp["bin"], "straight up")
    else:
        move("lift", grasp["x"], grasp["y"], tip_carry, rz, spc["lift"],
             "carried object %.0f mm below the fingertips clears the others by %.0f mm"
             % (hang, clear))
        other("to bin", "missing", "bin %s not taught (scripts/teach_pose.py bin_%s)"
              % (target["bin"], target["bin"]))
        carrying = False
    home = (cell["home"] or {}).get("flange")
    if home:
        move("home", home[0], home[1], home[2] - tcp, home[5], sp["travel"], "taught home pose")
    else:
        move("home", sx, sy, max(sz - tcp, tip_travel), start[5], sp["travel"],
             "back to the starting view (no home pose taught)")
    return steps, info


def grasp_xy(g):
    return (g["x"], g["y"])


def check(steps, info, cell, table_z):
    """Adds "problems" (list of strings) to every step; True if there are none."""
    ws = cell["workspace"]
    ok = True
    prev = None
    for s in steps:
        s["problems"] = pr = []
        if s["do"] == "missing":
            pr.append(s["why"])
        if s["step"] == "to bin" and cell.get("bin_wall_top_mm") is None:
            pr.append("bin wall height not set (bin_wall_top_mm)")
        pl = info.get("placement") or {}
        if s["step"] == "to bin" and pl.get("mode") == "none":
            pr.append(pl["why"])
        if s["step"].startswith("tilt") and s["step"].split()[-1].split("/")[0] == \
                s["step"].split("/")[-1] and pl.get("mode") == "tilt" and \
                info["tilt"]["camera_above_flange_mm"] < 50.0:
            pr.append("tipped, the camera would be %.0f mm above the flange (not above it)"
                      % info["tilt"]["camera_above_flange_mm"])
        if s["do"] != "MoveL":
            ok &= not pr
            continue
        x, y, z = s["flange"][:3]
        for v, (lo, hi), name in ((x, ws["x_mm"], "x"), (y, ws["y_mm"], "y"),
                                  (z, ws["flange_z_mm"], "flange z")):
            if not lo <= v <= hi:
                pr.append("%s %.0f outside the workspace [%.0f, %.0f]" % (name, v, lo, hi))
        if s["tip_z"] < table_z + cell["min_tip_above_table_mm"] - 1e-6:
            pr.append("fingertips %.1f mm above the table (min %.0f)"
                      % (s["tip_z"] - table_z, cell["min_tip_above_table_mm"]))
        if s["speed_pct"] > cell["max_speed_pct"]:
            pr.append("speed %.0f %% over the limit %.0f %%" % (s["speed_pct"],
                                                               cell["max_speed_pct"]))
        if prev is not None:
            t0, t1 = prev.get("tip", prev["flange"]), s.get("tip", s["flange"])
            sideways = math.hypot(t1[0] - t0[0], t1[1] - t0[1])
            s["turn_deg"] = abs(wrap(s["flange"][5] - prev["flange"][5]))
            if sideways > 1.0:
                low = min(s["tip_z"], prev["tip_z"])
                need = (info["top_others_z"] + cell["clearance_mm"] + info["hang_mm"]
                        if s["carry"] else info["top_all_z"] + cell["clearance_mm"])
                if low < need - 1e-6:
                    pr.append("moves %.0f mm sideways with the fingertips at %.0f, needs %.0f"
                              % (sideways, low, need))
        prev = s
        ok &= not pr
    return bool(ok)


def _self_test():
    ok = True

    def check_(name, cond, info=""):
        nonlocal ok
        ok &= bool(cond)
        print("%-50s %s  %s" % (name, "ok  " if cond else "FAIL", info))

    table, tcp = -5.7, 128.6
    # camera 107 mm off the flange axis at -135 deg, 34 mm below, tilted 10 deg
    a = math.radians(10.0)
    X = np.eye(4)
    X[:3, :3] = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    X[:3, 3] = [-75.8, -75.9, 34.4]
    f = look_pose((-350.0, 100.0), table, 30.0, X, 333.0)
    R = R_down(30.0)
    cam = np.array(f[:3]) + R @ X[:3, 3]
    d = R @ X[:3, 2]
    hit = cam + d * ((table - cam[2]) / d[2])
    check_("look: target on the optical axis, camera 333 mm up",
           np.allclose(hit[:2], [-350, 100]) and abs(cam[2] - table - 333) < 1e-9,
           "flange %s" % [round(v, 1) for v in f])

    cell = load_cell()
    cell["bins"]["D"] = {"flange": [-200.0, -350.0, 250.0, 180.0, 0.0, 0.0]}
    cell["bin_wall_top_mm"] = 60.0
    ruler = {"id": 3, "class": "ruler", "bin": "D", "base_mm": {"z_top": table + 34}}
    mug = {"id": 1, "class": "cup", "bin": "A", "base_mm": {"z_top": table + 95}}
    g = {"x": -357.6, "y": 192.8, "z": table + 17, "approach_z": table + 97, "rz_deg": 18.4,
         "open_mm": 40.0}
    low_start = [-387.3, 201.4, 147.0, -176.7, 4.7, -159.7]
    steps, info = sequence(ruler, g, [ruler, mug], cell, table, tcp, low_start, X)
    good = check(steps, info, cell, table)
    names = [s["step"] for s in steps]
    check_("ruler: rise first from a low start, all checks pass", good and names[0] == "rise",
           " ".join(names))
    check_("ruler: travel clears the 95 mm mug by 40 mm",
           abs(info["tip_travel_z"] - (table + 135)) < 1e-9, "%.1f" % info["tip_travel_z"])
    check_("ruler: carry = mug + 40 + 17 mm hang",
           abs(info["tip_carry_z"] - (table + 95 + 40 + 17)) < 1e-9, "%.1f" % info["tip_carry_z"])
    tb = next(s for s in steps if s["step"] == "to bin")
    check_("ruler: bin lower than carry -> over it at carry, then lower",
           abs(tb["tip_z"] - info["tip_carry_z"]) < 1e-9 and "lower" in names, tb["tip_z"])
    cell_hi = load_cell()
    cell_hi["bins"]["D"] = {"flange": [-200.0, -350.0, 400.0, 180.0, 0.0, 0.0]}
    cell_hi["bin_wall_top_mm"] = 60.0
    st, inf = sequence(ruler, g, [ruler, mug], cell_hi, table, tcp, low_start, X)
    tb = next(s for s in st if s["step"] == "to bin")
    check_("ruler: release pose above carry -> over the bin at its height",
           abs(tb["tip_z"] - (400 - tcp)) < 1e-9 and "lower" not in [s["step"] for s in st]
           and check(st, inf, cell_hi, table), tb["tip_z"])
    banana = {"id": 5, "class": "banana", "bin": "B", "base_mm": {"z_top": table + 35}}
    gb = dict(g, z=table + 15, approach_z=table + 95)
    steps, info = sequence(banana, gb, [banana, mug], cell, table, tcp, low_start, X)
    good = check(steps, info, cell, table)
    miss = [s for s in steps if s["do"] == "missing"]
    check_("banana: carried 180 mm higher; untaught bin -> not ok",
           abs(info["tip_carry_z"] - (table + 95 + 40 + 15 + 180)) < 1e-9 and not good and miss,
           miss[0]["why"] if miss else "")
    # a bin outside the workspace box and a too-fast speed are caught
    cell2 = load_cell()
    cell2["bins"]["D"] = {"flange": [-200.0, -500.0, 250.0, 180.0, 0.0, 0.0]}
    cell2["bin_wall_top_mm"] = 60.0
    cell2["speed_pct"]["grasp"] = 60.0
    steps, info = sequence(ruler, g, [ruler, mug], cell2, table, tcp, low_start, X)
    check(steps, info, cell2, table)
    probs = {s["step"]: s["problems"] for s in steps if s.get("problems")}
    check_("bin outside the box, grasp speed 60 % -> flagged",
           "to bin" in probs and "down" in probs, json.dumps(probs)[:120])
    # a sideways move too low is caught
    steps, info = sequence(ruler, g, [ruler, mug], cell, table, tcp, low_start, X)
    cl = next(s for s in steps if s["step"] == "close")["gripper"]
    check_("ruler: close to 100 % (closed), force 50 %; banana force 30 %",
           cl["pos_pct"] == 100 and cl["force_pct"] == 50 and
           next(s for s in sequence(banana, gb, [banana, mug], cell, table, tcp, low_start, X)[0]
                if s["step"] == "close")["gripper"]["force_pct"] == 30, cl)
    # tall bin walls: lifted straight up until the hanging ruler clears them, then level
    cell_w = load_cell()
    cell_w["bins"]["D"] = cell["bins"]["D"]
    cell_w["bin_wall_top_mm"] = 150.0
    st, inf = sequence(ruler, g, [ruler, mug], cell_w, table, tcp, low_start, X)
    lift, tb = (next(s for s in st if s["step"] == n) for n in ("lift", "to bin"))
    check_("bin walls 150 mm: lift to walls + 40 + hang, level to the bin",
           abs(lift["tip_z"] - (table + 150 + 40 + 17)) < 1e-9 and lift["tip_z"] == tb["tip_z"]
           and check(st, inf, cell_w, table), lift["tip_z"])
    cell_w["bin_wall_top_mm"] = None
    st, inf = sequence(ruler, g, [ruler, mug], cell_w, table, tcp, low_start, X)
    check_("bin wall height unknown -> not ok", not check(st, inf, cell_w, table),
           next(s for s in st if s["step"] == "to bin")["problems"])
    above = next(s for s in steps if s["step"] == "above")
    above["tip_z"] -= 80
    check_("sideways move too low -> flagged", not check(steps, info, cell, table),
           above["problems"])
    # --- bins: 120 mm square, bin D at (-433.1, -498.5) ---------------------------
    Xc = X.copy()
    Xc[:3, 3] = [-75.8, -75.9, 34.4]          # the calibrated camera: across the jaws

    def Rrpy(rx, ry, rz):
        cx, sx = math.cos(math.radians(rx)), math.sin(math.radians(rx))
        cy, sy = math.cos(math.radians(ry)), math.sin(math.radians(ry))
        cz, sz = math.cos(math.radians(rz)), math.sin(math.radians(rz))
        return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
                @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
                @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))

    cellb = load_cell()
    cellb["bin_wall_top_mm"] = 150.0
    cellb["workspace"] = {"x_mm": [-750.0, -50.0], "y_mm": [-560.0, 450.0],
                          "flange_z_mm": [120.0, 600.0]}          # as approved 2026-12-14
    bD = [-433.1, -498.5, 322.1, 180.0, 0.0, 86.7]
    for k in "ABCD":
        cellb["bins"][k] = {"flange": bD}
    case = {"id": 7, "class": "rdkx5_case", "bin": "C", "base_mm": {"z_top": table + 70}}
    gc = {"x": -480.0, "y": -40.0, "z": table + 50, "approach_z": table + 130, "rz_deg": -14.3,
          "jaw_deg": 30.7, "open_mm": 40.0, "rule": "across",
          "obj": {"length_mm": 126.0, "axis_deg": 120.7, "reach_mm": 64.0, "body_dir_deg": 0.0,
                  "body_off_mm": 0.0}}
    st, inf = sequence(case, gc, [case], cellb, table, tcp, low_start, Xc)
    tb = next(x for x in st if x["step"] == "to bin")
    axis_at_bin = (120.7 + (tb["flange"][5] - gc["rz_deg"])) % 180.0
    check_("RDK X5 case (126 mm): turned onto the bin's diagonal",
           inf["placement"]["mode"] == "diagonal" and min(abs(axis_at_bin - 45), abs(axis_at_bin - 135)) < 1e-6
           and check(st, inf, cellb, table), "long axis at the bin %.1f deg" % axis_at_bin)

    rul = {"id": 8, "class": "ruler", "bin": "D", "base_mm": {"z_top": table + 34}}
    gr_ = {"x": -410.0, "y": -30.0, "z": table + 17, "approach_z": table + 97, "rz_deg": 75.7,
           "jaw_deg": 120.7, "open_mm": 40.0, "rule": "across",
           "obj": {"length_mm": 244.0, "axis_deg": 30.7, "reach_mm": 123.0, "body_dir_deg": 0.0,
                   "body_off_mm": 0.0}}
    st, inf = sequence(rul, gr_, [rul], cellb, table, tcp, low_start, Xc)
    good = check(st, inf, cellb, table)
    tilt = [x for x in st if x["step"].startswith("tilt")]
    P = np.array(tilt[0]["tip"])
    held = max(np.linalg.norm(np.array(x["flange"][:3]) + Rrpy(*x["flange"][3:]) @ [0, 0, tcp] - P)
               for x in tilt)
    Rn = Rrpy(*tilt[-1]["flange"][3:])
    jb = math.radians(inf["placement"]["jaw_deg"])
    across = np.array([-math.sin(jb), math.cos(jb), 0.0])        # the ruler's long axis
    hang = Rn @ R_down(inf["placement"]["rz"]).T @ across          # where it points now
    want = math.degrees(math.atan2(498.5, 433.1))
    off = np.array(inf["tilt"]["flange_offset_mm"])
    check_("ruler (244 mm): tipped in hanging, fingertips held",
           inf["placement"]["mode"] == "tilt" and good and len(tilt) == 9 and held < 1e-6
           and abs(abs(hang[2]) - 1.0) < 1e-6,
           "fingertips moved %.1e mm; hanging axis %s" % (held, np.round(hang, 3)))
    check_("ruler: flange horizontal toward the robot, camera above it",
           abs(off[2]) < 1e-6 and abs(wrap(math.degrees(math.atan2(off[1], off[0])) - want)) < 1e-6
           and inf["tilt"]["camera_above_flange_mm"] > 50,
           "flange offset %s, camera %.0f mm above the flange" % (
               np.round(off, 1), inf["tilt"]["camera_above_flange_mm"]))
    names = [x["step"] for x in st]
    rel = names.index("release")
    check_("ruler: let go right after tipping, at the tilt height (no lowering)",
           names[rel - 1] == "tilt 9/9" and "lower" not in names and "up" not in names
           and abs(tilt[-1]["tip_z"] - 123 - (table + 150 + 40)) < 1e-6,
           "fingertips %.0f mm above the table, ruler end %.0f" % (
               tilt[-1]["tip_z"] - table, tilt[-1]["tip_z"] - 123 - table))
    rr = [Rrpy(*x["flange"][3:]) for x in tilt]
    check_("ruler: tilt poses round-trip through rx, ry, rz",
           all(np.allclose(Rrpy(*rpy(R)), R) for R in rr), "")

    ban = {"id": 9, "class": "banana", "bin": "B", "base_mm": {"z_top": table + 35}}
    # jaws across the stalk at 152 deg; the camera's side of the jaws at rz = 152 - 45
    jaw = 152.0
    rz_b = wrap(jaw - 45.0)
    perp = np.array([-math.sin(math.radians(jaw)), math.cos(math.radians(jaw))])
    cam_side = np.sign((R_down(rz_b) @ Xc[:3, 3])[:2] @ perp)
    away = math.degrees(math.atan2(*(-cam_side * perp)[::-1]))
    gb2 = {"x": -345.0, "y": -69.0, "z": table + 15, "approach_z": table + 95, "rz_deg": rz_b,
           "jaw_deg": jaw, "open_mm": 40.0, "rule": "stem",
           "obj": {"length_mm": 150.0, "axis_deg": 60.0, "reach_mm": 150.0,
                   "body_dir_deg": away, "body_off_mm": 70.0}}
    cellt = dict(cellb, placement_mode={})             # tipping still works when asked for
    st, inf = sequence(ban, gb2, [ban], cellt, table, tcp, low_start, Xc)
    check_("banana, camera away from its body: tipped body-down",
           inf["placement"]["mode"] == "tilt" and check(st, inf, cellb, table)
           and inf["tilt"]["camera_above_flange_mm"] > 50, inf["placement"]["why"])
    gb3 = dict(gb2, obj=dict(gb2["obj"], body_dir_deg=away + 180.0))
    st, inf = sequence(ban, gb3, [ban], cellt, table, tcp, low_start, Xc)
    check_("banana, camera on its body's side: onto the diagonal instead",
           inf["placement"]["mode"] == "diagonal", inf["placement"]["why"])
    # the banana by default (operator): dropped, centred, after 50 mm straight down
    st, inf = sequence(ban, gb3, [ban], cellb, table, tcp, low_start, Xc)
    names = [x["step"] for x in st]
    tb = next(x for x in st if x["step"] == "to bin")
    lo = next(x for x in st if x["step"] == "lower")
    cen = np.array(tb["tip"][:2]) + 70.0 * unit2(gb3["obj"]["body_dir_deg"] + tb["flange"][5]
                                                   - gb3["rz_deg"])
    check_("banana: centred over bin, straight down 50 mm, open, up; no tipping",
           inf["placement"]["mode"] == "drop" and abs(tb["tip_z"] - lo["tip_z"] - 50) < 1e-6
           and names.index("release") == names.index("lower") + 1
           and not any(n.startswith("tilt") for n in names) and np.allclose(cen, bD[:2])
           and check(st, inf, cellb, table), inf["placement"]["why"])
    # a mug held by its handle: its centre 49 mm from the grasp point, so the
    # fingertips go 49 mm off the bin's centre, the mug centred over it
    mugA = {"id": 10, "class": "cup", "bin": "A", "base_mm": {"z_top": table + 70}}
    gm = {"x": -471.6, "y": -183.5, "z": table + 45, "approach_z": table + 125, "rz_deg": 76.1,
          "jaw_deg": 120.5, "open_mm": 40.0, "rule": "handle",
          "obj": {"length_mm": 94.0, "axis_deg": 30.0, "reach_mm": 85.0,
                  "body_dir_deg": 30.5, "body_off_mm": 49.0}}
    st, inf = sequence(mugA, gm, [mugA], cellb, table, tcp, low_start, Xc)
    tb = next(x for x in st if x["step"] == "to bin")
    turn = tb["flange"][5] - gm["rz_deg"]
    cen = np.array(tb["tip"][:2]) + 49.0 * unit2(30.5 + turn)
    check_("mug by its handle: its centre over the bin's, fingertips 49 mm aside",
           np.allclose(cen, bD[:2]) and check(st, inf, cellb, table),
           "mug centre %s, bin %s" % (np.round(cen, 1), bD[:2]))
    # start view right above the object: a side view first, 120 mm away
    above_start = look_pose((-410.0, -30.0), table, 75.7, Xc, 333.0)
    st, inf = sequence(rul, gr_, [rul], cellb, table, tcp, above_start, Xc)
    names = [x["step"] for x in st]
    sv = next((x for x in st if x["step"] == "side view"), None)
    check_("start view above the object -> side view and dwell before the look",
           sv is not None and names.index("side view") + 2 == names.index("look")
           and check(st, inf, cellb, table), names[:5])
    # the side view's direction turned (IK alternatives), or none
    st90, _ = sequence(rul, gr_, [rul], cellb, table, tcp, above_start, Xc, side_dir_offset=90.0)
    sv90 = next(x for x in st90 if x["step"] == "side view")
    def axis_hit(f):                           # where the optical axis meets the table
        R_ = Rrpy(*f[3:])
        c_, d_ = np.array(f[:3]) + R_ @ Xc[:3, 3], R_ @ Xc[:3, 2]
        return (c_ + d_ * ((table - c_[2]) / d_[2]))[:2]
    a0 = axis_hit(sv["flange"]) - [gr_["x"], gr_["y"]]
    a1 = axis_hit(sv90["flange"]) - [gr_["x"], gr_["y"]]
    turn_ = wrap(math.degrees(math.atan2(a1[1], a1[0]) - math.atan2(a0[1], a0[0])))
    stn, _ = sequence(rul, gr_, [rul], cellb, table, tcp, above_start, Xc, side_dir_offset=None)
    check_("side view turned 90 deg round the object; None: no side view",
           abs(turn_ - 90.0) < 1.0 and "side view" not in [x["step"] for x in stn],
           "turned %.1f deg" % turn_)
    # the object turned 180 deg at the bin (flat): the mug still centred over it
    st2, inf2 = sequence(mugA, gm, [mugA], cellb, table, tcp, low_start, Xc, bin_turn=180.0)
    tb2 = next(x for x in st2 if x["step"] == "to bin")
    turn2 = tb2["flange"][5] - gm["rz_deg"]
    cen2 = np.array(tb2["tip"][:2]) + 49.0 * unit2(30.5 + turn2)
    check_("object turned 180 deg at the bin: still centred over it",
           np.allclose(cen2, bD[:2]) and abs(abs(wrap(tb2["flange"][5] - tb["flange"][5])) - 180) < 1e-6,
           "mug centre %s" % np.round(cen2, 1))
    st, inf = sequence(ban, gb3, [ban], cellb, table, tcp, low_start, Xc)
    sp_ = {x["step"]: x["speed_pct"] for x in st if x["do"] == "MoveL"}
    check_("banana carried at 10 %: lift, to bin, lower; the rest unchanged",
           sp_["lift"] == 10 and sp_["to bin"] == 10 and sp_["lower"] == 10
           and sp_["above"] == cellb["speed_pct"]["travel"], sp_)
    print("self-test", "passed" if ok else "FAILED")
    return ok


if __name__ == "__main__":
    raise SystemExit(0 if _self_test() else 1)
