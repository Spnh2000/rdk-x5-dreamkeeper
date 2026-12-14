#!/usr/bin/env python3
"""ROS 2 sorter, dry run: stable objects, their bins, positions on the table and the next object to pick.

/perception/detections (segmenter) -> tracks over frames -> /sorter/objects
(ai_msgs/PerceptionTargets with track ids, 10 Hz) and /sorter/status
(std_msgs/String with JSON, 2 Hz). DRY RUN: this node never talks to the arm.
It only reads the arm pose (/fr5/state from fr5_state_node, read only) and
decides what would be picked next, where and into which bin; arm commands
will go through the safety supervisor.

Tracking (camera pixels): detections are matched to tracks by box overlap
(IoU), the class is a confidence-weighted vote over the track. A track is
stable when it was seen in at least stable_frames of the last window frames
and its centre (for cups the mug body's centre: the outline's rectangle
grows and shrinks with the handle) moved less than max_move_px over them, so
a detection that
flickers for a frame or two (the mouse once taken for a cup) never becomes
stable. Tracks not seen for lost_s are dropped.

Position (base frame, mm), with the camera calibration (calib_dir) and the
arm pose: the outline of each stable object is projected onto the plane of
its top (table + its class height) and onto the table; the overlap is its
footprint (camera_model.footprint: a tall object seen off-centre shows its
side, which the overlap removes). From the footprint: centre, length, width
and the direction of the long side; for cups the mug body (largest circle
inside, handle ignored). The pose is used only if the arm state is fresh, the
arm stands still and came to rest before the frame was taken.

Height: measured when the object has been seen from two arm rests (e.g. home
and the bridge's look pose straight above it): the sorter keeps each stable
object's outline and the arm pose per rest (the last MAX_RESTS); for an
object seen before (same class, within VIEW_MATCH_MM, camera at least
MIN_BASELINE_MM away) camera_model.height_from_views finds the height where
the views' footprints agree. With an agreement (IoU) of at least
MIN_HEIGHT_IOU that height is used, else the class height (heights_mm; dark
cups cup_dark_height_mm) is the guess. Measured once per object and rest.

Graspable = stable, box not touching the image border (border_px: the object
is cut, look again from a better pose), position known, and cases and ruler
standing or lying the right way: their width on the table at most
max_width_mm for the class. The limits lie halfway between the narrow side
the gripper (30 mm) holds and the next side up, because the measured width of
a standing case reads up to ~7 mm wide (mask edges, a slight lean): a case
lying flat (63-67 mm) is rejected, a standing one (25 mm) is not.

Grasp (scripts/grasp_plan.py): for each graspable object where the fingers go,
which way they close and how deep, in the base frame: cases and ruler at the
centre across the long side, cups on the rim away from the handle, the banana
at its stalk; fingers and gripper body kept clear of every other object seen
(objects not yet stable by their outline on the table). No grasp -> not
graspable. The flange pose: fingertips + tcp_length_mm straight up; the
camera (calibrated position on the flange) is kept clear too.

Next object: the graspable one with the most free space around it (gap
between image boxes). The current choice is kept while it stays graspable,
unless another object has switch_margin_px more free space: the gaps change by
a few pixels from frame to frame, and two objects with about the same free
space would otherwise take turns.
Bins: cup -> A, banana -> B, rpi_case and rdkx5_case -> C, ruler -> D.

Run on the RDK X5 (normally via sorter.launch.py):
    source /opt/tros/humble/setup.bash
    python3 sorter_node.py
"""
import collections
import json
import math
import os
import signal
import sys
import time

import numpy as np
import rclpy
from ai_msgs.msg import Attribute, PerceptionTargets, Roi, Target
from rclpy.node import Node
from sensor_msgs.msg import RegionOfInterest
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
BINS = {"cup": "A", "banana": "B", "rpi_case": "C", "rdkx5_case": "C", "ruler": "D"}
# Largest footprint width (mm) per class that still means "gripped across the
# narrow side": cases 25 mm standing vs 63-67 mm lying flat; folded ruler 20 mm
# lying flat vs 34 mm on its side. Cups and the banana are gripped at the rim
# and the stem, not across their width: no limit.
MAX_WIDTH_MM = "rpi_case:45,rdkx5_case:45,ruler:28"
# Height of each class's top above the table (mm), as the objects lie or stand
# when sorted, measured 2026-12-11: white mug 95, dark mugs 70, banana lying 35,
# Raspberry Pi case on its edge 63, RDK X5 case on its edge 70, folded ruler 34.
# The class "cup" covers both mugs: a cup whose mask is darker than
# cup_dark_max_y (mean brightness, 0-255) gets cup_dark_height_mm.
HEIGHTS_MM = "cup:95,banana:35,rpi_case:63,rdkx5_case:70,ruler:34"
BOARD_THICKNESS_MM = 5.0    # calibration board with its plate: table = board surface - 5 mm
STILL_BEFORE_FRAME_NS = 100_000_000   # the arm must have rested this long before the frame
ARM_MAX_AGE_S = 0.5
GRASP_REUSE_S = 0.5
MAX_RESTS = 4             # arm rests whose views are kept for height measurement
VIEW_MATCH_MM = 50.0      # same object in another view: same class, within this
MIN_BASELINE_MM = 50.0    # cameras at least this far apart
MIN_HEIGHT_IOU = 0.6      # footprints from the views must agree this well


def iou(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    inter = w * h
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)


def gap(a, b):
    """Distance between two boxes (0 if they touch or overlap)."""
    dx = max(0.0, a[0] - b[2], b[0] - a[2])
    dy = max(0.0, a[1] - b[3], b[1] - a[3])
    return math.hypot(dx, dy)


def parse(msg):
    stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
    dets = []
    for t in msg.targets:
        if not t.rois:
            continue
        r = t.rois[0].rect
        a = {x.type: x.value for x in t.attributes}
        outline = next(([(p.x, p.y) for p in pts.point] for pts in t.points
                        if pts.type == "contour"), [])
        dets.append({"cls": t.type, "conf": t.rois[0].confidence, "attrs": a,
                     "box": (r.x_offset, r.y_offset, r.x_offset + r.width, r.y_offset + r.height),
                     "centre": (a.get("centre_x", r.x_offset + r.width / 2),
                                a.get("centre_y", r.y_offset + r.height / 2)),
                     "outline": outline, "stamp_ns": stamp_ns})
    return dets


def parse_mm(text):
    """"cls:mm,cls:mm" -> {cls: mm}"""
    out = {}
    for item in text.split(","):
        if item.strip():
            k, v = item.split(":")
            out[k.strip()] = float(v)
    return out


class Track:
    def __init__(self, tid, window):
        self.id = tid
        self.votes = collections.Counter()
        self.hits = collections.deque(maxlen=window)
        self.centres = collections.deque(maxlen=window)
        self.brightness = collections.deque(maxlen=window)
        self.det, self.last = None, 0.0

    def update(self, det, t):
        self.det, self.last = det, t
        self.votes[det["cls"]] += det["conf"]
        self.hits.append(True)
        a = det["attrs"]
        # a mug's outline rectangle grows and shrinks with its handle (centre
        # jumps up to 15 px between frames at rest); its body centre stays
        # within 3 px, so that is what must stay put
        self.centres.append((a["body_x"], a["body_y"]) if det["cls"] == "cup" and "body_x" in a
                            else det["centre"])
        if det["attrs"].get("mean_y", -1.0) >= 0:
            self.brightness.append(det["attrs"]["mean_y"])

    def miss(self):
        self.hits.append(False)

    @property
    def cls(self):
        return max(self.votes, key=self.votes.get)

    def mean_y(self):
        """Median brightness inside the mask over the window (-1 if unknown)."""
        b = sorted(self.brightness)
        return b[len(b) // 2] if b else -1.0

    def moved(self):
        cx, cy = self.centres[-1]
        return max(math.hypot(x - cx, y - cy) for x, y in self.centres)


class Sorter(Node):
    def __init__(self):
        super().__init__("sorter")
        for name, default in (("det_topic", "/perception/detections"),
                              ("objects_topic", "/sorter/objects"),
                              ("status_topic", "/sorter/status"),
                              ("arm_topic", "/fr5/state"),
                              ("calib_dir", os.path.join(os.path.dirname(HERE), "config")),
                              ("scripts_dir", os.path.join(os.path.dirname(HERE), "scripts")),
                              ("image_width", 1920), ("image_height", 1080),
                              ("window", 10), ("stable_frames", 8), ("max_move_px", 15.0),
                              ("lost_s", 0.5), ("match_iou", 0.3), ("border_px", 10),
                              ("switch_margin_px", 40.0),
                              ("max_width_mm", MAX_WIDTH_MM), ("heights_mm", HEIGHTS_MM),
                              ("cup_dark_height_mm", 70.0), ("cup_dark_max_y", 90.0),
                              ("board_thickness_mm", BOARD_THICKNESS_MM),
                              ("table_z_mm", float("nan")),
                              # gripper (scripts/grasp_plan.py), measured 2026-12-11: flange
                              # face to fingertips 128.6 mm (checked with the arm), fingers
                              # 5 mm thick open 40 mm, body a 35 x 50 x 85 mm box (radius:
                              # half its section's diagonal)
                              ("tcp_length_mm", 128.6), ("jaw_flange_deg", -45.0),
                              ("gripper_open_mm", 40.0), ("finger_length_mm", 30.0),
                              ("finger_thickness_mm", 5.0), ("finger_width_mm", 20.0),
                              ("gripper_body_r_mm", round(math.hypot(35.0, 50.0) / 2, 1)),
                              ("grasp_margin_mm", 3.0)):
            self.declare_parameter(name, default)
        self.p = {n: self.get_parameter(n).value for n in (
            "image_width", "image_height", "window", "stable_frames", "max_move_px", "lost_s",
            "match_iou", "border_px", "switch_margin_px")}
        self.heights = parse_mm(self.get_parameter("heights_mm").value)
        self.max_width = parse_mm(self.get_parameter("max_width_mm").value)
        self.cup_dark = (self.get_parameter("cup_dark_height_mm").value,
                         self.get_parameter("cup_dark_max_y").value)
        log = self.get_logger()

        self.cam, self.table_z = None, None
        try:
            sys.path.insert(0, self.get_parameter("scripts_dir").value)
            from camera_model import CameraModel
            import grasp_plan
            self.cam = CameraModel(self.get_parameter("calib_dir").value)
            self.gp = grasp_plan
            self.grasp_p = dict(grasp_plan.PARAMS, **{k: self.get_parameter(n).value for k, n in (
                ("tcp_len_mm", "tcp_length_mm"), ("jaw_flange_deg", "jaw_flange_deg"),
                ("open_mm", "gripper_open_mm"), ("finger_len_mm", "finger_length_mm"),
                ("finger_t_mm", "finger_thickness_mm"), ("finger_w_mm", "finger_width_mm"),
                ("body_r_mm", "gripper_body_r_mm"), ("margin_mm", "grasp_margin_mm"))})
            self.grasp_p["cam_flange_mm"] = tuple(float(v) for v in self.cam.X[:3, 3])
            tz = self.get_parameter("table_z_mm").value
            self.table_z = (self.cam.board_z - self.get_parameter("board_thickness_mm").value
                            if math.isnan(tz) else tz)
            acc = self.cam.accuracy or {}
            calib = ("calibrated: table at z %.1f mm, %.2f mm mean error on held-out views; "
                     "heights %s; dark cups (brightness <= %.0f) %.0f; max width %s" % (
                         self.table_z, acc.get("mm_mean", float("nan")),
                         ", ".join("%s %.0f" % kv for kv in self.heights.items()),
                         self.cup_dark[1], self.cup_dark[0],
                         ", ".join("%s %.0f" % kv for kv in self.max_width.items())))
            g = self.grasp_p
            calib += ("; gripper opens %.0f mm, fingertips %.1f mm from the flange, fingers %.0f "
                      "mm thick, body radius %.1f mm" % (g["open_mm"], g["tcp_len_mm"],
                                                         g["finger_t_mm"], g["body_r_mm"]))
        except (OSError, KeyError, ValueError, ImportError) as e:
            calib = "NO camera calibration (%s): positions and grasp width not available" % e

        self.tracks, self.next_id = [], 1
        self.view, self.next_obj, self.last_next = [], None, None
        self.geom = {}                      # track id -> shape on the table, for grasp planning
        self.grasp_cache = {}               # track id -> (arm rest start, time, plan)
        self.fp_cache = {}                  # track id -> ((arm rest start, height), time, base, geom)
        self.views = collections.OrderedDict()  # arm rest start -> {"pose", "objs": {id: view}}
        self.h_meas = {}                    # (arm rest start, track id) -> (h, iou, views) or None
        self.n_msgs, self.t_last_msg, self.t_rate = 0, None, time.monotonic()
        self.rate, self.header = 0.0, None
        self.arm, self.arm_t = None, None
        self.pub_objects = self.create_publisher(
            PerceptionTargets, self.get_parameter("objects_topic").value, 10)
        self.pub_status = self.create_publisher(String, self.get_parameter("status_topic").value, 10)
        self.create_subscription(PerceptionTargets, self.get_parameter("det_topic").value,
                                 self.on_detections, 10)
        self.create_subscription(String, self.get_parameter("arm_topic").value, self.on_arm, 10)
        self.create_timer(0.1, self.decide_and_publish)    # 10 Hz, as in the Stage 2 design
        self.create_timer(0.5, self.publish_status)
        log.info("DRY RUN, no arm commands; stable = %d of %d frames; %s" % (
            self.p["stable_frames"], self.p["window"], calib))

    # --- inputs -----------------------------------------------------------------
    def on_arm(self, msg):
        try:
            self.arm, self.arm_t = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def on_detections(self, msg):
        t = time.monotonic()
        self.n_msgs += 1
        self.t_last_msg = t
        dets = parse(msg)
        pairs = sorted(((iou(tr.det["box"], d["box"]), i, j)
                        for i, tr in enumerate(self.tracks) for j, d in enumerate(dets)),
                       reverse=True)
        used_t, used_d = set(), set()
        for v, i, j in pairs:
            if v < self.p["match_iou"]:
                break
            if i in used_t or j in used_d:
                continue
            self.tracks[i].update(dets[j], t)
            used_t.add(i)
            used_d.add(j)
        for i, tr in enumerate(self.tracks):
            if i not in used_t:
                tr.miss()
        for j, d in enumerate(dets):
            if j not in used_d:
                tr = Track(self.next_id, self.p["window"])
                tr.update(d, t)
                self.tracks.append(tr)
                self.next_id += 1
        self.tracks = [tr for tr in self.tracks if t - tr.last <= self.p["lost_s"]]
        self.header = msg.header

    # --- decisions --------------------------------------------------------------
    def arm_pose_for(self, stamp_ns):
        """(flange pose, None) if the arm pose is valid for a frame taken at
        stamp_ns, else (None, reason)."""
        if self.cam is None:
            return None, "not calibrated"
        a = self.arm
        if a is None or time.monotonic() - self.arm_t > ARM_MAX_AGE_S or not a.get("fresh"):
            return None, "no arm pose"
        if a["error"] != [0, 0]:
            return None, "arm error %s" % a["error"]
        if not a["still"] or not a["still_since_ns"] \
                or a["still_since_ns"] > stamp_ns - STILL_BEFORE_FRAME_NS:
            return None, "arm moving"
        return a["flange_pose"], None

    def height(self, cls, tr):
        if cls == "cup" and 0 <= tr.mean_y() <= self.cup_dark[1]:
            return self.cup_dark[0]
        return self.heights.get(cls)

    def locate(self, tid, cls, det, pose, h):
        """Footprint of a detection in the base frame, or None. Its shape goes
        to self.geom for the grasp planner."""
        if h is None or len(det["outline"]) < 3:
            return None
        fp = self.cam.footprint(det["outline"], pose, self.table_z + h, self.table_z,
                                circle=cls == "cup")
        if fp is None:
            return None
        out = {"x": fp["centre"][0], "y": fp["centre"][1], "z_top": self.table_z + h,
               "length": fp["length"], "width": fp["width"], "yaw_deg": fp["yaw_deg"]}
        if cls == "cup":                    # mug body: largest circle inside the footprint
            out.update({"x": fp["circle"][0], "y": fp["circle"][1], "body_r": fp["circle"][2]})
        out = {k: round(v, 1) for k, v in out.items()}
        geo = dict(out, id=tid, poly=fp["polygon"], circle=fp["circle"])
        geo["class"] = cls
        if cls == "banana":                 # the stalk lies low: its outline at that height
            stem = self.cam.to_plane(det["outline"], pose,
                                     self.table_z + self.grasp_p["stem_z_mm"])[:, :2]
            if not np.isnan(stem).any():
                geo["stem_poly"] = stem
        self.geom[tid] = geo
        return out

    def remember(self, rest, pose, tid, cls, outline, base):
        """Keep this rest's view of a stable object (latest outline)."""
        v = self.views.get(rest)
        if v is None:
            v = self.views[rest] = {"pose": list(pose), "objs": {},
                                    "cam": self.cam.T_base_camera(pose)[:3, 3]}
            while len(self.views) > MAX_RESTS:
                self.views.popitem(last=False)
        v["objs"][tid] = {"cls": cls, "outline": np.asarray(outline, float).copy(),
                          "xy": (base["x"], base["y"])}

    def measure_height(self, rest, pose, tid, cls, outline, base, h_class):
        """Height from this view and earlier ones of the same object, once per
        object and rest; None in h_meas if there is no other view or the views
        do not agree."""
        cam = self.views[rest]["cam"]
        views = [(outline, pose)]
        for r, v in self.views.items():
            if r == rest or np.linalg.norm(v["cam"] - cam) < MIN_BASELINE_MM:
                continue
            near = [o for o in v["objs"].values() if o["cls"] == cls and math.hypot(
                o["xy"][0] - base["x"], o["xy"][1] - base["y"]) < VIEW_MATCH_MM]
            if near:
                o = min(near, key=lambda o: math.hypot(o["xy"][0] - base["x"],
                                                       o["xy"][1] - base["y"]))
                views.append((o["outline"], v["pose"]))
        if len(views) < 2:
            return                          # try again when a view is added
        t0 = time.monotonic()
        h, q = self.cam.height_from_views(views, self.table_z)
        ok = h is not None and q >= MIN_HEIGHT_IOU
        self.h_meas[(rest, tid)] = (h, q, len(views)) if ok else None
        self.get_logger().info("height of %s #%d: %s from %d views (agreement %.2f, %.0f ms); "
                               "class height %s" % (
                                   cls, tid, "%.1f mm" % h if h is not None else "none",
                                   len(views), q, 1000 * (time.monotonic() - t0),
                                   "%.0f" % h_class if h_class is not None else "none")
                               + ("" if ok else ": not used"))
        if len(self.h_meas) > 200:
            for k in list(self.h_meas)[:100]:
                del self.h_meas[k]

    def evaluate(self, tr):
        p, d = self.p, tr.det
        cls, a, box = tr.cls, d["attrs"], d["box"]
        stable = sum(tr.hits) >= p["stable_frames"] and tr.moved() < p["max_move_px"]
        b = p["border_px"]
        at_border = (box[0] <= b or box[1] <= b or box[2] >= p["image_width"] - b
                     or box[3] >= p["image_height"] - b)
        base = None
        pose, no_pos = self.arm_pose_for(d["stamp_ns"])
        h = h_class = self.height(cls, tr)
        rest = self.arm.get("still_since_ns") if self.arm and self.arm.get("still") else None
        meas = self.h_meas.get((rest, tr.id)) if rest else None
        if meas:
            h = meas[0]
        if pose is not None:
            if stable:
                # while the arm stays at rest a footprint is reused for GRASP_REUSE_S:
                # computing all of them at 10 Hz took most of a core
                key = (self.arm.get("still_since_ns"), h)
                old = self.fp_cache.get(tr.id)
                if old and old[0] == key and time.monotonic() - old[1] <= GRASP_REUSE_S:
                    base = old[2]
                    self.geom[tr.id] = old[3]
                else:
                    base = self.locate(tr.id, cls, d, pose, h)
                    if base is not None:
                        self.fp_cache[tr.id] = (key, time.monotonic(), base, self.geom[tr.id])
                if base is None:
                    no_pos = "no footprint"
            if tr.id not in self.geom and h is not None and len(d["outline"]) >= 3:
                # not placed (yet): its outline on the table, which covers its footprint,
                # so grasps still keep clear of it
                rough = self.cam.to_plane(d["outline"], pose, self.table_z)[:, :2]
                if not np.isnan(rough).any():
                    self.geom[tr.id] = {"id": tr.id, "class": cls, "z_top": self.table_z + h,
                                        "poly": rough}
        if base is not None and rest and stable and len(d["outline"]) >= 3:
            self.remember(rest, pose, tr.id, cls, d["outline"], base)
            if (rest, tr.id) not in self.h_meas:
                self.measure_height(rest, pose, tr.id, cls, d["outline"], base, h_class)
        too_wide = base is not None and base["width"] > self.max_width.get(cls, math.inf)
        why = [w for w, bad in (("not stable", not stable), ("at image border", at_border),
                                (no_pos, stable and base is None),
                                ("too wide (%.0f mm)" % base["width"] if base else "", too_wide))
               if bad]
        if cls == "cup" and "body_x" in a:
            grasp = {"x": a["body_x"], "y": a["body_y"], "body_r_px": a.get("body_r", 0.0)}
        else:
            grasp = {"x": a.get("centre_x", d["centre"][0]), "y": a.get("centre_y", d["centre"][1]),
                     "angle_deg": a.get("angle_deg", 0.0)}
        return {"id": tr.id, "class": cls, "bin": BINS.get(cls, "?"), "conf": round(d["conf"], 2),
                "seen": sum(tr.hits), "stable": stable, "graspable": not why, "why_not": why,
                "box": [round(v) for v in box], "brightness": round(tr.mean_y()),
                "base_mm": base, "grasp": None,
                "height": None if h is None else {
                    "mm": round(h, 1), "src": "measured" if meas else "class",
                    "iou": round(meas[1], 2) if meas else None,
                    "views": meas[2] if meas else 1},
                "grasp_px": {k: round(v, 1) for k, v in grasp.items()}}

    def plan_grasps(self):
        """A grasp for every graspable object (scripts/grasp_plan.py); an object
        without one (fingers or gripper would touch something) is not graspable.
        A plan is reused for GRASP_REUSE_S while the arm stays at rest (new plans
        at once after it moved): planning all objects took ~25 ms per cycle, the
        banana's stalk search most of it. The arm bridge plans again before it
        acts."""
        if self.cam is None or self.arm is None:
            return
        rz = self.arm["flange_pose"][5]
        key = self.arm.get("still_since_ns")
        now = time.monotonic()
        cache = {}
        for o in self.view:
            if not o["graspable"] or o["id"] not in self.geom:
                continue
            old = self.grasp_cache.get(o["id"])
            if old and old[0] == key and now - old[1] <= GRASP_REUSE_S:
                g = old[2]
                cache[o["id"]] = old
            else:
                others = [g for i, g in self.geom.items() if i != o["id"]]
                g = self.gp.plan(self.geom[o["id"]], others, self.grasp_p, self.table_z, rz)
                cache[o["id"]] = (key, now, g)
            if "why" in g:
                o["graspable"] = False
                o["why_not"].append(g["why"])
                continue
            o["grasp"] = {k: [round(x, 1) for x in v] if isinstance(v, list) else
                          round(v, 1) if isinstance(v, float) else v for k, v in g.items()}
        self.grasp_cache = cache

    def choose(self):
        """The graspable object with the most free space around it; the current
        choice keeps its place unless another has switch_margin_px more."""
        best, best_key = None, None
        current = self.next_obj["id"] if self.next_obj else None
        for o in self.view:
            if not o["graspable"]:
                continue
            clearance = min((gap(o["box"], q["box"]) for q in self.view if q is not o),
                            default=1e9)
            if o["id"] == current:
                clearance += self.p["switch_margin_px"]
            key = (clearance, o["conf"])
            if best_key is None or key > best_key:
                best, best_key = o, key
        self.next_obj = best
        tag = (best["id"], best["class"]) if best else None
        if tag != self.last_next:
            self.last_next = tag
            if best:
                m = best["base_mm"]
                shape = ("body r %.1f mm" % m["body_r"] if "body_r" in m else
                         "%.1f x %.1f mm, long side at %.0f deg" % (m["length"], m["width"],
                                                                    m["yaw_deg"]))
                g = best["grasp"]
                grasp = ("; grasp (%s) at x %.1f y %.1f z %.1f, jaws at %.0f deg, flange rz %.0f "
                         "(wrist turn %.0f)" % (g["rule"], g["x"], g["y"], g["z"], g["jaw_deg"],
                                                g["rz_deg"], g["wrist_turn_deg"]) if g else "")
                self.get_logger().info("next: %s #%d -> bin %s, at x %.1f y %.1f mm (top z %.0f), %s%s"
                                       % (best["class"], best["id"], best["bin"], m["x"], m["y"],
                                          m["z_top"], shape, grasp))
            else:
                self.get_logger().info("next: nothing graspable")

    def decide_and_publish(self):
        """At 10 Hz: evaluate the tracks, choose the next object, publish them,
        stamped with the camera time of the last detections they include."""
        if self.header is None:
            return
        self.geom = {}
        live = {tr.id for tr in self.tracks}
        self.fp_cache = {i: v for i, v in self.fp_cache.items() if i in live}
        self.view = [self.evaluate(tr) for tr in self.tracks]
        self.plan_grasps()
        self.choose()
        out = PerceptionTargets()
        out.header, self.header = self.header, None
        out.fps = int(round(self.rate))
        for o in self.view:
            t = Target(type=o["class"], track_id=o["id"])
            x0, y0, x1, y1 = o["box"]
            t.rois.append(Roi(type=o["class"], confidence=float(o["conf"]), rect=RegionOfInterest(
                x_offset=int(max(0, x0)), y_offset=int(max(0, y0)),
                width=int(max(0, x1 - x0)), height=int(max(0, y1 - y0)))))
            attrs = {"bin": "ABCD".find(o["bin"]), "stable": o["stable"],
                     "graspable": o["graspable"], "seen": o["seen"],
                     "next": self.next_obj is not None and o["id"] == self.next_obj["id"],
                     "grasp_x": o["grasp_px"]["x"], "grasp_y": o["grasp_px"]["y"],
                     "grasp_angle_deg": o["grasp_px"].get("angle_deg", 0.0)}
            if o["base_mm"]:
                attrs.update({"base_" + k: v for k, v in o["base_mm"].items()})
            if o["grasp"]:
                attrs.update({"pick_" + k: o["grasp"][k] for k in ("x", "y", "z", "jaw_deg", "rz_deg")})
            t.attributes = [Attribute(type=k, value=float(v), confidence=1.0)
                            for k, v in attrs.items()]
            out.targets.append(t)
        self.pub_objects.publish(out)

    def publish_status(self):
        now = time.monotonic()
        self.rate = self.n_msgs / max(now - self.t_rate, 1e-3)
        self.n_msgs, self.t_rate = 0, now
        live = self.t_last_msg is not None and now - self.t_last_msg <= 1.0
        a = self.arm if self.arm_t is not None and now - self.arm_t <= ARM_MAX_AGE_S else None
        g = getattr(self, "grasp_p", None)
        status = {"state": "dry run" if live else "waiting for detections",
                  "detections_hz": round(self.rate, 1),
                  "cell": {"table_z_mm": self.table_z,
                           "tcp_length_mm": g["tcp_len_mm"] if g else None},
                  "arm": None if a is None else {k: a[k] for k in (
                      "fresh", "still", "error", "flange_pose")},
                  "objects": self.view if live else [],
                  "next": self.next_obj if live else None,
                  "per_bin": dict(collections.Counter(
                      o["bin"] for o in self.view if o["stable"])) if live else {}}
        self.pub_status.publish(String(data=json.dumps(status)))


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    rclpy.init()
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = Sorter()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
