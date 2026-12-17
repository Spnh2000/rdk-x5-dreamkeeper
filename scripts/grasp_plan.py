#!/usr/bin/env python3
"""Grasp plans for the desk sorter: where the fingers go, which way they close
and how deep, in the FR5 base frame (mm). Pure geometry, used by
ros/sorter_node.py; nothing here talks to the arm.

Gripper (Jodell EPG40-050, measured 2026-12-11): straight on the flange, a
35 x 50 x 85 mm box, fingertips 128.6 mm from the flange face (tcp_len_mm,
from the fingertip height with the arm; 120 mm by ruler);
the fingers (5 mm thick) open 40 mm (open_mm) and reach finger_len_mm (30)
below the body. Seen from above with the flange pointing down, they close
sideways to the camera: along jaw_flange_deg in the flange frame (the camera
sits at -135 deg, 34 mm below the flange face).

Rules (input: the object's footprint from camera_model.footprint):
  rpi_case, rdkx5_case, ruler  "across": at the footprint centre, the jaws
      across the long side, fingertips depth_mm below the top.
  cup  "handle": the handle is the footprint point farthest from the mug
      body's centre (more than handle_min_mm outside the body circle). The
      jaws close across it (tangential), in the middle of the handle: halfway
      between the mug body and the handle's outer edge first (operator
      2026-12-15; before: its outer bar), then places further out or in, every
      2 mm, at least handle_in_mm from either end; fingertips depth_mm["cup_handle"]
      below the rim: as deep as the gripper body stays above the rim, which
      it partly covers. Both fingers must clear the mug body, and the handle
      must fit between the open fingers. No handle seen: not graspable.
      (The older "rim" rule, one finger inside the mug, is still here.)
  banana  "stem": the outline projected at the stalk height (stem_z_mm),
      opened with a disc as wide as stem_max_mm: the largest piece the
      opening removes is the stalk; on it, the middle first (halfway between
      the body and the tip; operator's choice 2026-12-14: near the body the
      banana twisted out, at the very end the fingers slipped past it), then
      places further from the middle, as long as the finger pads clear the
      body and stay stem_tip_mm from the tip.

Clearance: each finger box (finger_t_mm along the jaws, finger_w_mm across,
plus margin_mm) must not touch any object whose top is above the fingertips;
the gripper body (a disc of body_r_mm, half the diagonal of its 35 x 50 mm
section, so any turn of the box is covered; finger_len_mm above the
fingertips) must not touch any object whose top reaches it; the camera (a
disc of cam_r_mm round its calibrated position, its lowest point
cam_below_mm under the camera centre) must not touch any object whose top
reaches it. For the rim and the stem, the outer finger(s) are also checked
against the object itself (handle, banana body). Objects the camera does not
know (not one of the five classes) are not seen: keep other things away from
the objects.

Flange pose: fingertips + tcp_len_mm straight up, rx 180, ry 0, and rz so the
jaws line up. Two rz do (the jaws are symmetric; the camera ends up on
opposite sides): the one nearer the current rz, the other if the camera
would touch something. For the banana the camera goes on the side away from
the banana's body first: tipped body-down over a bin (scripts/pick_plan.py),
the camera then ends up above the flange.

Each plan also gives the object's size for the bin ("obj"): length_mm and
axis_deg (longest extent of the footprint and its direction), reach_mm
(farthest footprint point from the grasp point) and body_dir_deg /
body_off_mm (from the grasp point to the footprint's centre).

    python3 grasp_plan.py          # self-test on a synthetic scene
"""
import functools
import math

import cv2
import numpy as np

PARAMS = {
    "open_mm": 40.0, "finger_t_mm": 5.0, "finger_w_mm": 20.0, "finger_len_mm": 30.0,
    "body_r_mm": math.hypot(35.0, 50.0) / 2, "margin_mm": 3.0, "cup_wall_mm": 5.0,
    "handle_keepout_deg": 60.0, "handle_min_mm": 8.0, "handle_in_mm": 5.0,
    "stem_z_mm": 14.0, "stem_max_mm": 22.0, "stem_tip_mm": 4.0,   # 15 -> 14 (operator)
    # operator 2026-12-15: short stalks too (11 mm seen, 21 needed): the finger pads
    # may reach this far over the banana's neck, stem_tip_mm 8 -> 4; a stalk of 9 mm
    "stem_overlap_mm": 8.0,
    # the banana grasp goes this much below the stalk height found above (the stalk
    # is looked for at stem_z_mm; operator 2026-12-14: 2 mm deeper)
    # operator 2026-12-15: deeper again -> fingertips 8 mm above the table, or as low as
    # the gripper body allows over the banana (8.5 mm for a 35 mm banana); the work
    # cell's hard floor is min_tip_above_table_mm, 5 mm
    "stem_down_mm": 6.0,
    "approach_mm": 80.0, "jaw_flange_deg": -45.0, "tcp_len_mm": 128.6,
    # camera centre in the flange frame (calibration; the sorter passes its own), size
    "cam_flange_mm": (-75.8, -75.9, 34.4), "cam_r_mm": 25.0, "cam_below_mm": 10.0,
    "depth_mm": {"rpi_case": 20.0, "rdkx5_case": 20.0, "ruler": 17.0, "cup": 20.0,
                 "cup_handle": 25.0},
}
RULE = {"rpi_case": "across", "rdkx5_case": "across", "ruler": "across", "cup": "handle",
        "banana": "stem"}
NARROW_SIDE_MM = {"rpi_case": 25.0, "rdkx5_case": 25.0, "ruler": 20.0}   # real, measured


def unit(deg):
    a = math.radians(deg)
    return np.array([math.cos(a), math.sin(a)])


def wrap(deg):
    """Angle in (-180, 180]."""
    return -((-deg + 180.0) % 360.0 - 180.0)


def inside(poly, pts):
    """Which points (M, 2) lie inside the polygon (N, 2), even-odd rule."""
    poly = np.asarray(poly, float)
    x, y = pts[:, :1], pts[:, 1:2]
    x0, y0 = poly[:, 0], poly[:, 1]
    x1, y1 = np.roll(x0, -1), np.roll(y0, -1)
    crosses = (y0 > y) != (y1 > y)
    with np.errstate(divide="ignore", invalid="ignore"):
        xi = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
    return ((crosses & (x < xi)).sum(axis=1) % 2) == 1


def far(c, radius, poly):
    """Is the polygon's bounding box farther than radius from c (quick reject)?"""
    lo, hi = poly.min(0), poly.max(0)
    return math.hypot(max(lo[0] - c[0], 0.0, c[0] - hi[0]),
                      max(lo[1] - c[1], 0.0, c[1] - hi[1])) > radius


@functools.lru_cache(maxsize=32)
def _grid(half_u, half_v, n):
    a, b = np.meshgrid(np.linspace(-half_u, half_u, n), np.linspace(-half_v, half_v, n))
    return a.reshape(-1, 1), b.reshape(-1, 1)


def box_hits(c, psi, half_u, half_v, poly, n=7):
    """Does the box (centre c, half sides along psi and across it) overlap the polygon?"""
    poly = np.asarray(poly, float)
    if far(c, math.hypot(half_u, half_v), poly):
        return False
    u, v = unit(psi), unit(psi + 90.0)
    a, b = _grid(half_u, half_v, n)
    samples = c + a * u + b * v
    corners = np.array([c + su * half_u * u + sv * half_v * v
                        for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    return bool(inside(poly, samples).any() or inside(corners, poly).any())


def disc_hits(c, r, poly):
    poly = np.asarray(poly, float)
    if far(c, r, poly):
        return False
    if np.hypot(*(poly - c).T).min() <= r:
        return True
    ang = np.radians(np.arange(0, 360, 20))
    ring = np.concatenate([[c], c + r * np.stack([np.cos(ang), np.sin(ang)], 1),
                           c + r / 2 * np.stack([np.cos(ang), np.sin(ang)], 1)])
    return bool(inside(poly, ring).any())


def wrists(psi, p, current_rz):
    """The two flange rz that line the jaws up with psi (base frame), the one
    nearer current_rz first."""
    rz0 = wrap(psi + p["jaw_flange_deg"])
    return sorted((rz0, wrap(rz0 + 180.0)), key=lambda a: abs(wrap(a - current_rz)))


def camera_at(g, z, rz, p):
    """Camera centre (x, y) and its lowest point (z) with the fingertips at
    (g, z) and the flange pointing down (rx 180, ry 0) at rz."""
    cx, cy, cz = p["cam_flange_mm"]
    a = math.radians(rz)                     # Rz(rz) Rx(180) applied to (cx, cy, cz)
    return (g + [cx * math.cos(a) + cy * math.sin(a), cx * math.sin(a) - cy * math.cos(a)],
            z + p["tcp_len_mm"] - cz - p["cam_below_mm"])


def fingers(g, psi, p):
    off = p["open_mm"] / 2 + p["finger_t_mm"] / 2
    u = unit(psi)
    return g - off * u, g + off * u


def blocked(g, psi, z, rz, target, others, p, own_fingers=()):
    """Why the grasp would touch something, or None."""
    m = p["margin_mm"]
    hu, hv = p["finger_t_mm"] / 2 + m, p["finger_w_mm"] / 2 + m
    fs = fingers(g, psi, p)
    body_z = z + p["finger_len_mm"]
    if target["z_top"] > body_z - m:
        return "too deep for the fingers"
    for o in others:
        if o["z_top"] > z - m and any(box_hits(f, psi, hu, hv, o["poly"]) for f in fs):
            return "fingers would touch %s #%d" % (o["class"], o["id"])
        if o["z_top"] > body_z - m and disc_hits(g, p["body_r_mm"] + m, o["poly"]):
            return "gripper would touch %s #%d" % (o["class"], o["id"])
    for i in own_fingers:
        if box_hits(fs[i], psi, hu, hv, target["poly"]):
            return "a finger would touch the %s itself" % target["class"]
    if not math.isnan(p["tcp_len_mm"]):
        cam, cam_z = camera_at(g, z, rz, p)
        for o in [target] + list(others):
            if o["z_top"] > cam_z - m and disc_hits(cam, p["cam_r_mm"] + m, o["poly"]):
                return "camera would touch %s #%d" % (o["class"], o["id"])
    return None


def candidates_across(o, p):
    psi = (o["yaw_deg"] + 90.0) % 180.0
    return [(np.array([o["x"], o["y"]]), psi, o["z_top"] - p["depth_mm"][o["class"]])], (), None


def candidates_rim(o, p):
    cx, cy, r = o["circle"]
    c = np.array([cx, cy])
    poly = np.asarray(o["poly"], float)
    d = np.hypot(*(poly - c).T)
    handle = None
    if d.max() > r + 8.0:                         # something sticks out of the body: the handle
        hx, hy = poly[d.argmax()] - c
        handle = math.degrees(math.atan2(hy, hx))
    rg = r - p["cup_wall_mm"] / 2
    # the inside finger (psi = phi: finger 0 inside, finger 1 outside) must fit in the
    # mug; the same at every phi: its farthest corner from the mug's axis
    near = abs(rg - p["open_mm"] / 2 - p["finger_t_mm"] / 2) + p["finger_t_mm"] / 2
    if math.hypot(near, p["finger_w_mm"] / 2) > r - p["cup_wall_mm"]:
        return [], (), "mug too narrow for a finger inside (body r %.0f mm)" % r
    z = o["z_top"] - p["depth_mm"]["cup"]
    out = [(c + rg * unit(phi), float(phi), z) for phi in range(0, 360, 15)
           if handle is None or abs(wrap(phi - handle)) >= p["handle_keepout_deg"]]
    return out, (1,), None


def candidates_handle(o, p):
    """Places on the mug's handle: jaws across it, on its outer bar."""
    cx, cy, r = o["circle"]
    c = np.array([cx, cy])
    poly = np.asarray(o["poly"], float)
    d = np.hypot(*(poly - c).T)
    if d.max() <= r + p["handle_min_mm"]:
        return [], (), "no handle seen (nothing sticks out of the mug body)"
    # the handle: the outer half of what sticks out, near the farthest point (a mug
    # seen off-centre has a footprint a few mm wider than its inscribed circle all
    # round: 2026-12-14 that counted as a 75 mm "handle")
    far_dir = math.atan2(*(poly[d.argmax()] - c)[::-1])
    ang = np.arctan2(poly[:, 1] - c[1], poly[:, 0] - c[0])
    near = np.abs((ang - far_dir + math.pi) % (2 * math.pi) - math.pi) < math.radians(50)
    part = poly[near & (d > r + 0.5 * (d.max() - r))]
    phi = math.degrees(math.atan2(*(part.mean(0) - c)[::-1]))
    psi = phi + 90.0                              # jaws across the handle
    u, v = unit(phi), unit(psi)
    outer = float(((part - c) @ u).max())         # the handle's outer edge
    width = float(np.ptp((part - c) @ v)) if len(part) >= 2 else 0.0
    if width > p["open_mm"] - 2 * p["margin_mm"]:
        return [], (), "handle %.0f mm wide, the fingers open %.0f" % (width, p["open_mm"])
    ang = np.radians(np.arange(0, 360, 10))
    body = np.stack([cx + r * np.cos(ang), cy + r * np.sin(ang)], 1)
    hu, hv = p["finger_t_mm"] / 2 + p["margin_mm"], p["finger_w_mm"] / 2 + p["margin_mm"]
    z = o["z_top"] - p["depth_mm"]["cup_handle"]
    # along the handle from the body out: the middle first (operator 2026-12-15)
    stick = outer - r                             # how far it sticks out of the body
    backs = np.arange(p["handle_in_mm"], stick - p["handle_in_mm"] + 1e-9, 2.0)
    backs = sorted(backs, key=lambda b: abs(b - stick / 2.0)) or [p["handle_in_mm"]]
    out = []
    for back in backs:
        g = c + (outer - back) * u
        if not any(box_hits(f, psi, hu, hv, body) for f in fingers(g, psi, p)):
            out.append((g, psi, z))
    return out, (), None if out else "fingers would touch the mug body beside the handle"


def candidates_stem(o, p, table_z, res=1.0):
    """Places along the banana's stalk: the outline at the stalk height, opened
    with a disc as wide as stem_max_mm; what the opening removes is narrower
    than that, and its largest piece is the stalk (the blossom end is
    shorter). Along it, distance from the banana body: from where the finger
    pads reach no more than stem_overlap_mm over the body out to stem_tip_mm
    from the tip, every 2 mm."""
    if o.get("stem_poly") is None:
        return [], (0, 1), "no outline at the stalk height"
    poly = np.asarray(o["stem_poly"], float)
    r = int(p["stem_max_mm"] / 2 / res)
    lo = poly.min(0) - (r + 4) * res
    w, h = (np.ceil((poly.max(0) - lo) / res).astype(int) + r + 5).tolist()
    img = np.zeros((h, w), np.uint8)
    cv2.fillPoly(img, [np.round((poly - lo) / res).astype(np.int32)], 255)
    # opening with a disc of radius r by two distance transforms (a 45 px disc kernel
    # took 150 ms on the A55): erode = farther than r from the edge, dilate back by r
    core = np.where(cv2.distanceTransform(img, cv2.DIST_L2, 5) > r, 0, 255).astype(np.uint8)
    body = np.where((cv2.distanceTransform(core, cv2.DIST_L2, 5) <= r) & (img > 0),
                    255, 0).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(cv2.subtract(img, body))
    if n < 2 or not body.any():
        return [], (0, 1), "no stem: no part narrower than %.0f mm" % p["stem_max_mm"]
    ys, xs = np.nonzero(labels == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA])))
    d = cv2.distanceTransform(cv2.bitwise_not(body), cv2.DIST_L2, 5)[ys, xs] * res
    pts = np.stack([xs, ys], 1) * res + lo
    pad = (p["finger_w_mm"] / 2 + p["margin_mm"]           # finger pad half-width along the stalk,
           - p.get("stem_overlap_mm", 0.0))               # less what may reach over the neck
    if d.max() < pad + p["stem_tip_mm"]:
        return [], (0, 1), "no stem: the narrow end is %.0f mm long, %.0f needed" % (
            d.max(), pad + p["stem_tip_mm"])

    def centre(at):
        sel = np.abs(d - at) <= 1.0
        return pts[sel].mean(0) if sel.sum() >= 3 else None

    # as deep as asked (stem_down_mm below the stalk height), but the gripper body
    # (finger_len_mm above the fingertips) stays margin_mm + 0.5 above the banana's top
    z = max(table_z + p["stem_z_mm"] - p.get("stem_down_mm", 0.0),
            o["z_top"] - p["finger_len_mm"] + p["margin_mm"] + 0.5)
    out = []
    for at in np.arange(pad, d.max() - p["stem_tip_mm"] + 1e-9, 2.0):
        c, a, b = centre(at), centre(max(at - 4.0, 1.0)), centre(min(at + 4.0, d.max() - 1.0))
        if c is None or a is None or b is None or np.allclose(a, b):
            continue
        psi = (math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) + 90.0) % 180.0
        out.append((abs(at - d.max() / 2.0), (c, psi, z)))
    # the middle of the stalk first (operator 2026-12-14: near the body the banana
    # twisted out, at the very end the fingers slipped past it twice)
    out = [cand for _, cand in sorted(out, key=lambda t: t[0])]
    return out, (0, 1), None if out else "no stem"


def plan(target, others, p, table_z, current_rz):
    """Grasp for target (dict: id, class, x, y, z_top, yaw_deg, poly; cups:
    circle; banana: stem_poly), or {"rule", "why"} when there is none.
    others: the other objects (id, class, z_top, poly)."""
    rule = RULE.get(target["class"])
    if rule == "across":
        cands, own, why = candidates_across(target, p)
    elif rule == "rim":
        cands, own, why = candidates_rim(target, p)
    elif rule == "handle":
        cands, own, why = candidates_handle(target, p)
    elif rule == "stem":
        cands, own, why = candidates_stem(target, p, table_z)
    else:
        return {"rule": None, "why": "no grasp rule for %s" % target["class"]}
    turn = lambda rz: abs(wrap(rz - current_rz))
    tries = [(g, psi, z, rz) for g, psi, z in cands for rz in wrists(psi, p, current_rz)]
    if rule == "rim":                       # any place round the rim: least wrist turn first
        tries.sort(key=lambda t: turn(t[3]))
    if rule == "stem" and not math.isnan(p["tcp_len_mm"]):
        # same order of places along the stalk; of each place's two wrist turns, the
        # one with the camera away from the banana's body first
        cen = poly_centre(target["poly"])
        tries = [t for k, (g, psi, z) in enumerate(cands) for t in sorted(
            [(g, psi, z, rz) for rz in wrists(psi, p, current_rz)],
            key=lambda t: -float(np.hypot(*(camera_at(t[0], t[2], t[3], p)[0] - cen))))]
    first_block = None
    for g, psi, z, rz in tries:
        block = blocked(g, psi, z, rz, target, others, p, own)
        if block is None:
            out = {"rule": rule, "x": float(g[0]), "y": float(g[1]), "z": float(z),
                   "jaw_deg": float(psi % 180.0), "approach_z": float(z + p["approach_mm"]),
                   "rz_deg": rz, "wrist_turn_deg": turn(rz), "open_mm": p["open_mm"],
                   "flange": None}
            if target["class"] in NARROW_SIDE_MM:
                out["jaw_gap_mm"] = (p["open_mm"] - NARROW_SIDE_MM[target["class"]]) / 2
            if not math.isnan(p["tcp_len_mm"]):
                out["flange"] = [out["x"], out["y"], out["z"] + p["tcp_len_mm"], 180.0, 0.0, rz]
            out["obj"] = extent(target["poly"], g)
            # the jaws are symmetric: the other wrist turn grips the same way; offered
            # to the arm bridge when the controller's IK refuses this one
            rz2 = wrap(rz + 180.0)
            out["rz_alt"] = rz2 if blocked(g, psi, z, rz2, target, others, p, own) is None \
                else None
            return out
        first_block = first_block or block
    return {"rule": rule, "why": why or first_block or "no place to grasp"}


def poly_centre(poly):
    """Area centre of a polygon (x, y)."""
    m = cv2.moments(np.asarray(poly, np.float32).reshape(-1, 1, 2))
    if abs(m["m00"]) < 1e-9:
        return np.asarray(poly, float).mean(0)
    return np.array([m["m10"] / m["m00"], m["m01"] / m["m00"]])


def extent(poly, g):
    """Size of the object for the bin, from its footprint and the grasp point."""
    poly = np.asarray(poly, float)
    c = poly_centre(poly)
    w, vec = np.linalg.eigh(np.cov((poly - c).T))
    axis = vec[:, int(np.argmax(w))]
    proj = (poly - c) @ axis
    off = c - np.asarray(g, float)
    return {"length_mm": float(np.ptp(proj)),
            "axis_deg": float(math.degrees(math.atan2(axis[1], axis[0])) % 180.0),
            "reach_mm": float(np.hypot(*(poly - np.asarray(g, float)).T).max()),
            "body_dir_deg": float(math.degrees(math.atan2(off[1], off[0]))),
            "body_off_mm": float(np.hypot(*off))}


# --- self-test -------------------------------------------------------------------
def _rect(c, length, width, yaw):
    u, v = unit(yaw), unit(yaw + 90.0)
    return np.array([c + su * length / 2 * u + sv * width / 2 * v
                     for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1))])


def _self_test():
    p = dict(PARAMS)
    table = -5.7
    ok = True

    def check(name, cond, info):
        nonlocal ok
        ok &= bool(cond)
        print("%-46s %s  %s" % (name, "ok  " if cond else "FAIL", info))

    # a case standing on its edge, alone
    case = {"id": 1, "class": "rpi_case", "x": -300.0, "y": 0.0, "z_top": table + 63,
            "yaw_deg": 30.0, "poly": _rect(np.array([-300.0, 0.0]), 98, 25, 30)}
    g = plan(case, [], p, table, 40.0)
    check("case: centre, jaws across, 20 mm deep",
          abs(g["x"] + 300) < 1e-6 and abs(g["jaw_deg"] - 120) < 1e-6
          and abs(g["z"] - (table + 43)) < 1e-6, g)
    check("case: flange rz lines the jaws up, nearest rz",
          abs(wrap(g["rz_deg"] - g["jaw_deg"] - p["jaw_flange_deg"]) % 180) < 1e-6
          and g["wrist_turn_deg"] <= 90 and abs(g["flange"][2] - (g["z"] + p["tcp_len_mm"])) < 1e-6, g)
    # a tall box right beside the case, along the jaw direction: a finger would hit it
    nb = {"id": 2, "class": "cup", "z_top": table + 95,
          "poly": _rect(np.array([-300.0, 0.0]) + 28 * unit(120), 60, 10, 30)}
    g = plan(case, [nb], p, table, 40.0)
    check("case: neighbour 28 mm away across -> blocked", "why" in g, g.get("why"))
    nb["poly"] = _rect(np.array([-300.0, 0.0]) + 38 * unit(120), 60, 10, 30)
    g = plan(case, [nb], p, table, 40.0)
    check("case: same neighbour 38 mm away -> body hits", "why" in g and "gripper" in g["why"],
          g.get("why"))
    nb["poly"] = _rect(np.array([-300.0, 0.0]) + 60 * unit(120), 60, 10, 30)
    g = plan(case, [nb], p, table, 40.0)
    check("case: same neighbour 60 mm away -> free", "why" not in g, g.get("why", "free"))
    nb["poly"] = _rect(np.array([-300.0, 0.0]) + 38 * unit(120), 60, 10, 30)
    nb["z_top"] = table + 20                     # low neighbour: under the gripper body
    g = plan(case, [nb], p, table, 40.0)
    check("case: low neighbour 38 mm away -> free", "why" not in g, g.get("why", "free"))

    # a mug (r 32) with its handle pointing +x
    ang = np.radians(np.arange(0, 360, 10))
    body = np.stack([-200 + 32 * np.cos(ang), -100 + 32 * np.sin(ang)], 1)
    handle = _rect(np.array([-200 + 32 + 10.0, -100.0]), 24, 12, 0)
    poly = cv2.convexHull(np.concatenate([body, handle]).astype(np.float32)).reshape(-1, 2)
    mug = {"id": 3, "class": "cup", "x": -200.0, "y": -100.0, "z_top": table + 70,
           "circle": [-200.0, -100.0, 32.0], "poly": poly, "yaw_deg": 0.0}
    g = plan(mug, [], p, table, 0.0)
    check("mug: in the middle of the handle (32..54 mm out: 43), jaws across it",
          g.get("rule") == "handle" and abs(g["y"] + 100) < 1.0 and 41 <= g["x"] + 200 <= 45
          and abs(wrap(2 * (g["jaw_deg"] - 90)) / 2) < 3, g)
    check("mug: 25 mm below the rim (gripper body above it)",
          abs(g.get("z", 0) - (table + 45)) < 1e-6, g.get("z"))
    g2 = plan(dict(mug, poly=body), [], p, table, 0.0)
    check("mug without a handle -> not graspable", "why" in g2 and "handle" in g2["why"],
          g2.get("why"))
    old = RULE["cup"]
    RULE["cup"] = "rim"
    try:
        g3 = plan(mug, [], p, table, 0.0)
    finally:
        RULE["cup"] = old
    phi = math.degrees(math.atan2(g3["y"] + 100, g3["x"] + 200))
    check("mug, rim rule: >= 60 deg from the handle",
          abs(math.hypot(g3["x"] + 200, g3["y"] + 100) - 29.5) < 1e-6 and abs(wrap(phi)) >= 60,
          g3)

    # banana: curved body 38 mm wide, a 12 mm stalk 32 mm long at one end, a tapered tip
    s = np.arange(-90, 91, 2.0)
    width = np.clip(38 - np.maximum(0, np.abs(s) - 50) * 0.9, 9, None)
    width[s > 58] = 12.0                                         # stalk at +s
    centre = np.stack([s, 0.004 * s ** 2], 1)
    rot = np.array([[math.cos(0.5), -math.sin(0.5)], [math.sin(0.5), math.cos(0.5)]])
    left = (centre + np.stack([np.zeros_like(s), width / 2], 1)) @ rot.T + [-400, -50]
    right = (centre - np.stack([np.zeros_like(s), width / 2], 1)) @ rot.T + [-400, -50]
    bpoly = np.concatenate([left, right[::-1]])
    banana = {"id": 4, "class": "banana", "x": -400.0, "y": -50.0, "z_top": table + 35,
              "yaw_deg": 0.0, "poly": bpoly, "stem_poly": bpoly}
    g = plan(banana, [], p, table, 0.0)
    stalk_end = (np.array([[90.0, 0.004 * 90 ** 2]]) @ rot.T + [-400, -50])[0]
    d = math.hypot(g["x"] - stalk_end[0], g["y"] - stalk_end[1]) if "x" in g else -1
    check("banana: in the middle of the stalk (12-20 mm from its tip), fingertips 8.5 mm up "
          "(35 mm banana: the gripper body 3.5 mm above its top)",
          "x" in g and 12 <= d <= 20 and abs(g["z"] - (table + 8.5)) < 1e-6,
          g if "x" not in g else "%.1f mm from the stalk tip, jaws %.0f deg" % (d, g["jaw_deg"]))
    at = np.linalg.solve(rot, np.array([g.get("x", 0), g.get("y", 0)]) - [-400, -50])[0]
    tangent = math.degrees(0.5 + math.atan(2 * 0.004 * at))
    check("banana: jaws across the stalk",
          "x" in g and abs(wrap(2 * (g["jaw_deg"] - tangent - 90)) / 2) < 6,
          "jaws %.0f, stalk direction %.0f" % (g.get("jaw_deg", -1), tangent))

    # the camera, about 94 mm above the fingertips: the stalk grasp brings its lowest point
    # to about 99 mm above the table, just over the white mug (95 mm). A mug 5 mm taller
    # than that where the camera would be -> the other wrist turn; one on each side ->
    # blocked
    g0 = plan(banana, [], p, table, 0.0)
    circle = np.radians(np.arange(0, 360, 20))
    tall = camera_at(np.array([g0["x"], g0["y"]]), g0["z"], g0["rz_deg"], p)[1] + 5

    def white_mug(c, i):
        return {"id": i, "class": "cup", "z_top": tall,
                "poly": np.stack([c[0] + 35 * np.cos(circle), c[1] + 35 * np.sin(circle)], 1)}
    at = np.array([g0["x"], g0["y"]])
    near = white_mug(camera_at(at, g0["z"], g0["rz_deg"], p)[0], 7)
    g1 = plan(banana, [near], p, table, 0.0)
    check("camera: tall mug under it -> other wrist turn",
          "x" in g1 and abs(abs(wrap(g1["rz_deg"] - g0["rz_deg"])) - 180) < 1e-6,
          "rz %.0f -> %s" % (g0["rz_deg"], g1.get("rz_deg", g1.get("why"))))
    far = white_mug(camera_at(at, g0["z"], wrap(g0["rz_deg"] + 180), p)[0], 8)
    g2 = plan(banana, [near, far], p, table, 0.0)
    check("camera: tall mugs on both sides -> blocked",
          "why" in g2 and "camera" in g2["why"], g2.get("why"))
    print("self-test", "passed" if ok else "FAILED")
    return ok


if __name__ == "__main__":
    raise SystemExit(0 if _self_test() else 1)
