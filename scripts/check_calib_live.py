#!/usr/bin/env python3
"""Check the camera calibration live, with the ChArUco board where it lay during the calibration.

Subscribes to /image_raw (1920x1080 NV12 from imx708_cam_node) and /fr5/state
(fr5_state_node, read only). For --frames frames taken while the arm stands
still, the detected board corners are mapped onto the board plane with
camera_model (pixel -> ray -> base frame, using the live arm pose) and
compared with the board position stored by the calibration
(config/hand_eye_fr5.json, T_base_board). Errors in mm.

If the board was not moved since the calibration, this checks the whole live
chain: camera frames, the arm pose from fr5_state_node, the lens and hand-eye
calibration. Move the arm between runs to check other poses.

    source /opt/tros/humble/setup.bash
    python3 check_calib_live.py --frames 5     # while sorter.launch.py runs
"""
import argparse
import json
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from camera_model import CameraModel  # noqa: E402
from capture_calib import detect, make_board, make_detector  # noqa: E402


class Check(Node):
    def __init__(self, args):
        super().__init__("check_calib_live")
        self.args = args
        self.cam = CameraModel(args.calib_dir)
        with open(os.path.join(args.calib_dir, "hand_eye_fr5.json")) as f:
            he = json.load(f)
        self.B = np.array(he["T_base_board"])
        b = he["board"]
        board = make_board(argparse.Namespace(board=b["squares"], square_mm=b["square_mm"],
                                              marker_mm=b["marker_mm"], dict=b["dict"]))
        self.board, self.detector = board, make_detector(board)
        self.arm, self.results, self.done = None, [], False
        self.create_subscription(String, "/fr5/state", self.on_arm, 10)
        self.create_subscription(Image, "/image_raw", self.on_image, 1)

    def on_arm(self, msg):
        self.arm = json.loads(msg.data)

    def on_image(self, msg):
        a = self.arm
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self.done or a is None or not a["fresh"] or not a["still"] or a["error"] != [0, 0] \
                or not a["still_since_ns"] or a["still_since_ns"] > stamp - 100_000_000:
            return
        w, h = msg.width, msg.height
        gray = np.frombuffer(msg.data, np.uint8)[:w * h].reshape(h, w)
        corners, ids = detect(self.detector, gray)
        if ids is None or len(ids) < 6:
            print("board not seen (%d corners)" % (0 if ids is None else len(ids)), flush=True)
            return
        obj, img = self.board.matchImagePoints(corners, ids)
        obj = obj.reshape(-1, 3)
        truth = obj @ self.B[:3, :3].T + self.B[:3, 3]
        seen = self.cam.to_plane(img.reshape(-1, 2), a["flange_pose"], float(self.B[2, 3]))
        err = np.linalg.norm(seen[:, :2] - truth[:, :2], axis=1)
        self.results.append(err)
        print("frame %d: %d corners, error mean %.2f mm, max %.2f mm (flange %s)" % (
            len(self.results), len(err), err.mean(), err.max(),
            ", ".join("%.1f" % v for v in a["flange_pose"])), flush=True)
        if len(self.results) >= self.args.frames:
            self.done = True


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--frames", type=int, default=5)
    ap.add_argument("--timeout", type=float, default=20.0)
    ap.add_argument("--calib-dir", default=os.path.join(os.path.dirname(HERE), "config"))
    args = ap.parse_args()
    rclpy.init()
    node = Check(args)
    t_end = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and not node.done and time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        if node.results:
            e = np.concatenate(node.results)
            print("all: %d corners in %d frames, mean %.2f mm, max %.2f mm" % (
                len(e), len(node.results), e.mean(), e.max()))
        else:
            print("no usable frame (arm moving, no arm state, or board not seen)")
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if node.results else 1


if __name__ == "__main__":
    sys.exit(main())
