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
  lower    straight down to the taught release pose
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
    "extra_hang_mm": {"banana": 180.0},
    "speed_pct": {"travel": 20.0, "approach": 10.0, "grasp": 5.0, "lift": 10.0, "bin": 10.0},
    "max_speed_pct": 30.0,
    "workspace": {"x_mm": [-750.0, -100.0], "y_mm": [-450.0, 450.0],
                  "flange_z_mm": [120.0, 600.0]},
    "min_tip_above_table_mm": 5.0,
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


def sequence(target, grasp, objects, cell, table_z, tcp, start, X):
    """The steps for one object. target: the sorter's object (class, bin, id,
    base_mm); grasp: its grasp plan; objects: everything in view; start: the
    flange pose now; X: camera pose in the flange frame. Returns (steps, info)."""
    tops = {o["id"]: o["base_mm"]["z_top"] for o in objects if o.get("base_mm")}
    tops[target["id"]] = target["base_mm"]["z_top"]
    top_all = max(tops.values())
    top_others = max((z for i, z in tops.items() if i != target["id"]), default=table_z)
    clear = cell["clearance_mm"]
    sp = cell["speed_pct"]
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
                      "tip_z": float(tip_z), "why": why})

    def other(name, do, why, **kw):
        steps.append(dict({"step": name, "do": do, "why": why}, **kw))

    sx, sy, sz = start[:3]
    if sz - tcp < tip_travel - 1e-6:
        move("rise", sx, sy, tip_travel, start[5], sp["travel"],
             "straight up to travel height first", rx=start[3], ry=start[4])
    look = look_pose(grasp_xy(grasp), table_z, rz, X, cell["look_camera_height_mm"])
    move("look", look[0], look[1], look[2] - tcp, rz, sp["travel"],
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
        tip_bin = max(tip_carry, bf[2] - tcp,
                      table_z + (wall if wall is not None else 0.0) + clear + hang)
        info["tip_bin_z"] = tip_bin
        move("lift", grasp["x"], grasp["y"], tip_bin, rz, sp["lift"],
             "carried object (%.0f mm below the fingertips) clears the other objects and "
             "the bin walls by %.0f mm" % (hang, clear))
        move("to bin", bf[0], bf[1], tip_bin, rz, sp["travel"], "over bin %s" % target["bin"])
        lower = bf[2] - tcp < tip_bin - 1e-6
        if lower:
            move("lower", bf[0], bf[1], bf[2] - tcp, rz, sp["bin"], "to the taught release pose")
        grip("release", gr["open_pct"], "open %.0f mm" % grasp["open_mm"], "open, no fault")
        carrying = False
        if lower:
            move("up", bf[0], bf[1], tip_bin, rz, sp["bin"], "straight up")
    else:
        move("lift", grasp["x"], grasp["y"], tip_carry, rz, sp["lift"],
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
            sideways = math.hypot(x - prev["flange"][0], y - prev["flange"][1])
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
    print("self-test", "passed" if ok else "FAILED")
    return ok


if __name__ == "__main__":
    raise SystemExit(0 if _self_test() else 1)
