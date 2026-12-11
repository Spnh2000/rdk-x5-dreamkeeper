#!/usr/bin/env python3
"""ROS 2 sorter, dry run: stable objects, their bins and the next object to pick.

/perception/detections (segmenter) -> tracks over frames -> /sorter/objects
(ai_msgs/PerceptionTargets with track ids, 10 Hz) and /sorter/status
(std_msgs/String with JSON, 2 Hz). DRY RUN: this node never talks to the arm. It only decides
what would be picked next and into which bin; arm commands will go through
the safety supervisor once the camera is calibrated.

Tracking: detections are matched to tracks by box overlap (IoU), the class is
a confidence-weighted vote over the track. A track is stable when it was seen
in at least stable_frames of the last window frames and its centre moved
less than max_move_px over them, so a detection that flickers for a frame or
two (the mouse once taken for a cup) never becomes stable. Tracks not seen
for lost_s are dropped.

Graspable = stable, box not touching the image border (border_px: the object
is cut, look again from a better pose), and, once the camera is calibrated
(mm_per_px > 0), cases and ruler narrower than gripper_max_mm across the grasp
(a case lying flat is too wide). Grasp point in pixels: cases, ruler and
banana: centre of the minimum-area rectangle, fingers across its short side
(banana stem grasp later); cup: centre of the mug body (largest circle inside
the mask, handle ignored; the rim grasp comes with the arm calibration).

Next object: the graspable one with the most free space around it.
Bins: cup -> A, banana -> B, rpi_case and rdkx5_case -> C, ruler -> D.

Run on the RDK X5 (normally via sorter.launch.py):
    source /opt/tros/humble/setup.bash
    python3 sorter_node.py
"""
import collections
import json
import math
import signal
import time

import rclpy
from ai_msgs.msg import Attribute, PerceptionTargets, Roi, Target
from rclpy.node import Node
from sensor_msgs.msg import RegionOfInterest
from std_msgs.msg import String

BINS = {"cup": "A", "banana": "B", "rpi_case": "C", "rdkx5_case": "C", "ruler": "D"}
NARROW = ("rpi_case", "rdkx5_case", "ruler")      # gripped across their narrow side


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
    dets = []
    for t in msg.targets:
        if not t.rois:
            continue
        r = t.rois[0].rect
        a = {x.type: x.value for x in t.attributes}
        dets.append({"cls": t.type, "conf": t.rois[0].confidence, "attrs": a,
                     "box": (r.x_offset, r.y_offset, r.x_offset + r.width, r.y_offset + r.height),
                     "centre": (a.get("centre_x", r.x_offset + r.width / 2),
                                a.get("centre_y", r.y_offset + r.height / 2))})
    return dets


class Track:
    def __init__(self, tid, window):
        self.id = tid
        self.votes = collections.Counter()
        self.hits = collections.deque(maxlen=window)
        self.centres = collections.deque(maxlen=window)
        self.det, self.last = None, 0.0

    def update(self, det, t):
        self.det, self.last = det, t
        self.votes[det["cls"]] += det["conf"]
        self.hits.append(True)
        self.centres.append(det["centre"])

    def miss(self):
        self.hits.append(False)

    @property
    def cls(self):
        return max(self.votes, key=self.votes.get)

    def moved(self):
        cx, cy = self.centres[-1]
        return max(math.hypot(x - cx, y - cy) for x, y in self.centres)


class Sorter(Node):
    def __init__(self):
        super().__init__("sorter")
        for name, default in (("det_topic", "/perception/detections"),
                              ("objects_topic", "/sorter/objects"),
                              ("status_topic", "/sorter/status"),
                              ("image_width", 1920), ("image_height", 1080),
                              ("window", 10), ("stable_frames", 8), ("max_move_px", 15.0),
                              ("lost_s", 0.5), ("match_iou", 0.3), ("border_px", 10),
                              ("mm_per_px", 0.0), ("gripper_max_mm", 28.0)):
            self.declare_parameter(name, default)
        self.p = {n: self.get_parameter(n).value for n in (
            "image_width", "image_height", "window", "stable_frames", "max_move_px", "lost_s",
            "match_iou", "border_px", "mm_per_px", "gripper_max_mm")}
        self.tracks, self.next_id = [], 1
        self.view, self.next_obj, self.last_next = [], None, None
        self.n_msgs, self.t_last_msg, self.t_rate = 0, None, time.monotonic()
        self.rate = 0.0
        self.pub_objects = self.create_publisher(
            PerceptionTargets, self.get_parameter("objects_topic").value, 10)
        self.pub_status = self.create_publisher(String, self.get_parameter("status_topic").value, 10)
        self.create_subscription(PerceptionTargets, self.get_parameter("det_topic").value,
                                 self.on_detections, 10)
        self.header = None
        self.create_timer(0.1, self.publish_objects)      # 10 Hz, as in the Stage 2 design
        self.create_timer(0.5, self.publish_status)
        calib = ("grasp width check at %.3f mm/px" % self.p["mm_per_px"]
                 if self.p["mm_per_px"] > 0 else "no camera calibration yet: grasp width not checked")
        self.get_logger().info("DRY RUN, no arm commands; stable = %d of %d frames; %s" % (
            self.p["stable_frames"], self.p["window"], calib))

    # --- tracking -----------------------------------------------------------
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
        self.view = [self.evaluate(tr) for tr in self.tracks]
        self.choose()
        self.header = msg.header

    def evaluate(self, tr):
        p, d = self.p, tr.det
        cls, a, box = tr.cls, d["attrs"], d["box"]
        stable = sum(tr.hits) >= p["stable_frames"] and tr.moved() < p["max_move_px"]
        b = p["border_px"]
        at_border = (box[0] <= b or box[1] <= b or box[2] >= p["image_width"] - b
                     or box[3] >= p["image_height"] - b)
        width_mm = a.get("width_px", 0.0) * p["mm_per_px"] if p["mm_per_px"] > 0 else None
        too_wide = cls in NARROW and width_mm is not None and width_mm > p["gripper_max_mm"]
        why = [w for w, bad in (("not stable", not stable), ("at image border", at_border),
                                ("too wide", too_wide)) if bad]
        if cls == "cup" and "body_x" in a:
            grasp = {"x": a["body_x"], "y": a["body_y"], "body_r_px": a.get("body_r", 0.0)}
        else:
            grasp = {"x": a.get("centre_x", d["centre"][0]), "y": a.get("centre_y", d["centre"][1]),
                     "angle_deg": a.get("angle_deg", 0.0)}
        return {"id": tr.id, "class": cls, "bin": BINS.get(cls, "?"), "conf": round(d["conf"], 2),
                "seen": sum(tr.hits), "stable": stable, "graspable": not why, "why_not": why,
                "box": [round(v) for v in box], "width_mm": width_mm,
                "grasp": {k: round(v, 1) for k, v in grasp.items()}}

    def choose(self):
        """The graspable object with the most free space around it."""
        best, best_key = None, None
        for o in self.view:
            if not o["graspable"]:
                continue
            clearance = min((gap(o["box"], q["box"]) for q in self.view if q is not o),
                            default=1e9)
            key = (clearance, o["conf"])
            if best_key is None or key > best_key:
                best, best_key = o, key
        self.next_obj = best
        tag = (best["id"], best["class"]) if best else None
        if tag != self.last_next:
            self.last_next = tag
            if best:
                g = best["grasp"]
                self.get_logger().info("next: %s #%d -> bin %s, grasp at (%.0f, %.0f) px%s" % (
                    best["class"], best["id"], best["bin"], g["x"], g["y"],
                    ", angle %.0f deg" % g["angle_deg"] if "angle_deg" in g else ""))
            else:
                self.get_logger().info("next: nothing graspable")

    # --- output ---------------------------------------------------------------
    def publish_objects(self):
        """Latest tracks at 10 Hz, stamped with the camera time of the last
        detections they include."""
        if self.header is None:
            return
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
                     "grasp_x": o["grasp"]["x"], "grasp_y": o["grasp"]["y"],
                     "grasp_angle_deg": o["grasp"].get("angle_deg", 0.0)}
            t.attributes = [Attribute(type=k, value=float(v), confidence=1.0)
                            for k, v in attrs.items()]
            out.targets.append(t)
        self.pub_objects.publish(out)

    def publish_status(self):
        now = time.monotonic()
        self.rate = self.n_msgs / max(now - self.t_rate, 1e-3)
        self.n_msgs, self.t_rate = 0, now
        if self.t_last_msg is None or now - self.t_last_msg > 1.0:
            state = "waiting for detections"
        else:
            state = "dry run"
        status = {"state": state, "detections_hz": round(self.rate, 1),
                  "objects": self.view if state == "dry run" else [],
                  "next": self.next_obj if state == "dry run" else None,
                  "per_bin": dict(collections.Counter(
                      o["bin"] for o in self.view if o["stable"])) if state == "dry run" else {}}
        self.pub_status.publish(String(data=json.dumps(status)))


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    rclpy.init()
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = Sorter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
