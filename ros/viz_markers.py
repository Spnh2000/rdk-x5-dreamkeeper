#!/usr/bin/env python3
"""Markers and joint states for the RViz view (viz/view.launch.py). Reads only.

In:   /sorter/status    objects (position, size, height, bin, grasp)
      /fr5_bridge/plan  the bridge's latest plan (fingertip path)
      /fr5/joint_states the arm's joints (j1..j6, radians)
      /fr5/state        gripper position (0 % open, 100 % closed)
      /sorter/view/compressed  the camera picture with outlines (JPEG, from the board)
Out:  /viz/camera       that picture decoded (bgr8), for RViz's Image display
      /viz/joint_states j1..j6 and the two finger joints, for robot_state_publisher
      /viz/markers      MarkerArray in base_link (metres): table, work-cell box, bins
                        (config/workcell.json), objects coloured by bin with labels,
                        grasp fingers, the planned fingertip path, the camera's view
                        cone (frame camera, from the calibration)

Runs on the laptop next to RViz (or on the board). Parameters: config_dir
(../config), rate_hz (2).
"""
import json
import math
import os
import signal

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CompressedImage, Image, JointState
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
BIN_COLOR = {"A": (0.85, 0.25, 0.25), "B": (0.95, 0.80, 0.15), "C": (0.25, 0.45, 0.90),
             "D": (0.25, 0.75, 0.35), "?": (0.6, 0.6, 0.6)}
BIN_NAME = {"A": "A cups", "B": "B banana", "C": "C cases", "D": "D ruler"}
OPEN_MM, FINGER_T_MM = 40.0, 5.0


def rgba(rgb, a=1.0):
    return ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(a))


def quat_z(deg):
    h = math.radians(deg) / 2
    return 0.0, 0.0, math.sin(h), math.cos(h)


class Viz(Node):
    def __init__(self):
        super().__init__("viz_markers")
        self.declare_parameter("config_dir", os.path.join(os.path.dirname(HERE), "config"))
        self.declare_parameter("rate_hz", 2.0)
        cfg = self.get_parameter("config_dir").value
        with open(os.path.join(cfg, "workcell.json")) as f:
            self.cell = json.load(f)
        with open(os.path.join(cfg, "hand_eye_fr5.json")) as f:
            he = json.load(f)
        with open(os.path.join(cfg, he["camera_file"])) as f:
            self.cam = json.load(f)
        self.status, self.plan, self.grip_pct = None, None, 0.0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/sorter/status", self.on_status, 10)
        self.create_subscription(String, "/fr5_bridge/plan", self.on_plan, latched)
        self.create_subscription(String, "/fr5/state", self.on_state, 10)
        self.create_subscription(JointState, "/fr5/joint_states", self.on_joints, 10)
        self.pub_js = self.create_publisher(JointState, "/viz/joint_states", 10)
        self.pub_img = self.create_publisher(Image, "/viz/camera", 2)
        self.create_subscription(CompressedImage, "/sorter/view/compressed", self.on_view, 2)
        self.pub_m = self.create_publisher(MarkerArray, "/viz/markers", 10)
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.publish)
        self.get_logger().info("RViz markers on /viz/markers, joints on /viz/joint_states")

    # --- inputs ---------------------------------------------------------------
    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def on_plan(self, msg):
        self.plan = json.loads(msg.data)

    def on_view(self, msg):
        import cv2
        import numpy as np
        bgr = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            return
        out = Image()
        out.header = msg.header
        out.height, out.width = bgr.shape[:2]
        out.encoding, out.step = "bgr8", bgr.shape[1] * 3
        out.data = bgr.tobytes()
        self.pub_img.publish(out)

    def on_state(self, msg):
        g = json.loads(msg.data).get("gripper") or {}
        self.grip_pct = float(g.get("position_pct", self.grip_pct))

    def on_joints(self, msg):
        gap = OPEN_MM * (1.0 - min(100.0, max(0.0, self.grip_pct)) / 100.0)
        off = (gap / 2 + FINGER_T_MM / 2) / 1000.0
        out = JointState()
        out.header = msg.header
        # the board's clock is not synced (it says 2000): stamp with this computer's
        # clock, as the markers are, so RViz can place markers in the robot's frames
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = list(msg.name) + ["finger_left", "finger_right"]
        out.position = list(msg.position) + [off, off]
        self.pub_js.publish(out)

    # --- markers --------------------------------------------------------------
    def marker(self, ns, mid, mtype, frame="base_link"):
        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def box(self, ns, mid, xyz, size, rgb, alpha=1.0, yaw=0.0):
        m = self.marker(ns, mid, Marker.CUBE)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz
        (m.pose.orientation.x, m.pose.orientation.y,
         m.pose.orientation.z, m.pose.orientation.w) = quat_z(yaw)
        m.scale.x, m.scale.y, m.scale.z = size
        m.color = rgba(rgb, alpha)
        return m

    def text(self, ns, mid, xyz, txt, rgb=(1, 1, 1), size=0.02):
        m = self.marker(ns, mid, Marker.TEXT_VIEW_FACING)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz
        m.scale.z, m.text, m.color = size, txt, rgba(rgb)
        return m

    def publish(self):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        st = self.status or {}
        tz = ((st.get("cell") or {}).get("table_z_mm") or -5.7) / 1000.0
        c = self.cell
        ws = c["workspace"]
        x0, x1 = (v / 1000.0 for v in ws["x_mm"])
        y0, y1 = (v / 1000.0 for v in ws["y_mm"])
        # table under the work cell, and the work-cell box (flange limits) as lines
        arr.markers.append(self.box("table", 0, ((x0 + x1) / 2, (y0 + y1) / 2, tz - 0.003),
                                    (x1 - x0 + 0.1, y1 - y0 + 0.1, 0.006), (0.75, 0.75, 0.78), 0.6))
        z0, z1 = (v / 1000.0 for v in ws["flange_z_mm"])
        m = self.marker("workcell", 0, Marker.LINE_LIST)
        m.scale.x, m.color = 0.002, rgba((0.9, 0.5, 0.1), 0.6)
        corners = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
        for i, a in enumerate(corners):
            for b in corners[i + 1:]:
                if sum(abs(p - q) > 1e-9 for p, q in zip(a, b)) == 1:
                    m.points += [Point(x=a[0], y=a[1], z=a[2]), Point(x=b[0], y=b[1], z=b[2])]
        arr.markers.append(m)
        # bins: four walls each, coloured by bin
        inner = c.get("bin_inner_mm", 120.0) / 1000.0
        wall = c.get("bin_wall_top_mm", 150.0) / 1000.0
        t = 0.004
        k = 0
        for name, b in (c.get("bins") or {}).items():
            if not b:
                continue
            bx, by = b["flange"][0] / 1000.0, b["flange"][1] / 1000.0
            col = BIN_COLOR.get(name, BIN_COLOR["?"])
            for dx, dy, sx, sy in ((inner / 2 + t / 2, 0, t, inner + 2 * t),
                                   (-inner / 2 - t / 2, 0, t, inner + 2 * t),
                                   (0, inner / 2 + t / 2, inner, t),
                                   (0, -inner / 2 - t / 2, inner, t)):
                arr.markers.append(self.box("bins", k, (bx + dx, by + dy, tz + wall / 2),
                                            (sx, sy, wall), col, 0.55))
                k += 1
            arr.markers.append(self.text("bin_labels", k, (bx, by, tz + wall + 0.03),
                                         BIN_NAME.get(name, name), col, 0.03))
            k += 1
        # objects, labels, grasp fingers
        for i, o in enumerate(st.get("objects", [])):
            mm = o.get("base_mm")
            if not mm:
                continue
            h = (mm["z_top"] / 1000.0) - tz
            col = BIN_COLOR.get(o.get("bin", "?"), BIN_COLOR["?"])
            alpha = 0.9 if o.get("graspable") else 0.35
            if "body_r" in mm:
                m = self.marker("objects", i, Marker.CYLINDER)
                m.pose.position.x, m.pose.position.y = mm["x"] / 1000.0, mm["y"] / 1000.0
                m.pose.position.z = tz + h / 2
                m.scale.x = m.scale.y = 2 * mm["body_r"] / 1000.0
                m.scale.z, m.color = h, rgba(col, alpha)
            else:
                m = self.box("objects", i, (mm["x"] / 1000.0, mm["y"] / 1000.0, tz + h / 2),
                             (mm["length"] / 1000.0, mm["width"] / 1000.0, h), col, alpha,
                             mm.get("yaw_deg", 0.0))
            arr.markers.append(m)
            hs = o.get("height") or {}
            label = "%s #%d -> %s\n%s mm (%s)%s" % (
                o["class"], o["id"], o.get("bin", "?"), hs.get("mm", "?"), hs.get("src", "?"),
                "" if o.get("graspable") else "\n" + ", ".join(o.get("why_not", [])))
            arr.markers.append(self.text("labels", i, (mm["x"] / 1000.0, mm["y"] / 1000.0,
                                                       mm["z_top"] / 1000.0 + 0.04), label))
            g = o.get("grasp")
            if g:
                jaw = math.radians(g["jaw_deg"])
                off = (OPEN_MM / 2 + FINGER_T_MM / 2) / 1000.0
                for s, sign in enumerate((-1, 1)):
                    fx = g["x"] / 1000.0 + sign * off * math.cos(jaw)
                    fy = g["y"] / 1000.0 + sign * off * math.sin(jaw)
                    arr.markers.append(self.box("grasp", 2 * i + s, (fx, fy, g["z"] / 1000.0 + 0.015),
                                                (0.005, 0.020, 0.030), (1, 1, 1), 0.9,
                                                g["jaw_deg"]))
        # the bridge's plan: fingertip path through its moves
        p = self.plan
        if p and p.get("steps"):
            m = self.marker("plan", 0, Marker.LINE_STRIP)
            m.scale.x = 0.003
            m.color = rgba((0.1, 0.9, 0.9) if p.get("ok") else (0.9, 0.2, 0.2), 0.9)
            pts = [s["tip"] for s in p["steps"] if s.get("do") == "MoveL" and s.get("tip")]
            m.points = [Point(x=q[0] / 1000.0, y=q[1] / 1000.0, z=q[2] / 1000.0) for q in pts]
            arr.markers.append(m)
            for j, s in enumerate(p["steps"]):
                if s.get("step") in ("look", "down", "to bin", "release", "home") and s.get("tip"):
                    q = s["tip"]
                    arr.markers.append(self.text("plan_steps", j, (q[0] / 1000.0, q[1] / 1000.0,
                                                                  q[2] / 1000.0 + 0.02),
                                                 s["step"], (0.1, 0.9, 0.9), 0.018))
        # camera view cone (frame camera: z forward), 333 mm deep
        K, (w, hgt) = self.cam["K"], self.cam["image_size"]
        depth = 0.333
        m = self.marker("camera_view", 0, Marker.LINE_LIST, frame="camera")
        m.scale.x, m.color = 0.0015, rgba((1.0, 0.6, 0.0), 0.8)
        cs = [((u - K[0][2]) / K[0][0] * depth, (v - K[1][2]) / K[1][1] * depth, depth)
              for u, v in ((0, 0), (w, 0), (w, hgt), (0, hgt))]
        for a_, b_ in zip(cs, cs[1:] + cs[:1]):
            m.points += [Point(x=a_[0], y=a_[1], z=a_[2]), Point(x=b_[0], y=b_[1], z=b_[2])]
        for q in cs:
            m.points += [Point(), Point(x=q[0], y=q[1], z=q[2])]
        arr.markers.append(m)
        self.pub_m.publish(arr)


def main():
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    rclpy.init()
    node = Viz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
