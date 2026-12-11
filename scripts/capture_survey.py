#!/usr/bin/env python3
"""Capture one IMX708 image plus the FR5 pose it was taken from (session A2).

Each run opens the camera, lets auto exposure settle, checks that the arm
stands still, grabs one frame and writes three files:
    <out>/<label>.jpg    colour image (from NV12)
    <out>/<label>.nv12   raw NV12 frame, as the BPU pipeline sees it
    <out>/<label>.json   arm pose: tool pose, flange pose, joints, tool and
                         work-object frames and offsets, time stamps

With --check it only measures the frame rate and brightness and saves
nothing (to test the camera without taking a picture).

The script only reads from the arm. Run it on the RDK X5 (the camera class
imports rclpy, so source TogetheROS first):
    source /opt/tros/humble/setup.bash
    FR5_IP=<controller ip> python3 capture_survey.py --label survey_01
    python3 capture_survey.py --check --no-arm

Only one program may open /dev/video8: stop the camera node first.
"""
import argparse
import json
import os
import sys
import time

import cv2
import numpy as np

STILL_SPEED_MM_S = 0.5   # tool speed below this counts as standing still
SETTLE_FRAMES = 30       # frames to drop while auto exposure settles


def arm_snapshot(robot):
    """Arm state from the 8 ms state stream (port 20005). The direct XML-RPC
    queries fail while the controller reports an error, the stream does not."""
    s = robot.robot_state_pkg
    return {
        "time": time.time(),
        "tcp_pose": [float(v) for v in s.tl_cur_pos],
        "flange_pose": [float(v) for v in s.flange_cur_pos],
        "joints_deg": [float(v) for v in s.jt_cur_pos],
        "tool": int(s.tool),
        "wobj": int(s.user),
        "tool_offset": [float(v) for v in s.toolCoord],
        "wobj_offset": [float(v) for v in s.wobjCoord],
        "tcp_speed_mm_s": float(s.actual_TCP_CmpSpeed[0]),
        "motion_done": int(s.motion_done),
        "error": [int(s.main_code), int(s.sub_code)],
        # controller clock of the packet: if it stops, the stream is stale
        "robot_time_ms": ((int(s.hour) * 60 + int(s.minute)) * 60 + int(s.second)) * 1000
        + int(s.millisecond),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--label", help="file name without extension, e.g. survey_01")
    ap.add_argument("--out", default=os.path.expanduser("~/survey"))
    ap.add_argument("--device", default="/dev/video8")
    ap.add_argument("--width", type=int, default=1920)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--node", default=os.path.expanduser("~/imx708_ros"),
                    help="folder with imx708_cam_node.py (V4L2 capture class)")
    ap.add_argument("--ip", default=os.environ.get("FR5_IP"))
    ap.add_argument("--sdk", default=os.path.expanduser("~/fairino_sdk"))
    ap.add_argument("--no-arm", action="store_true", help="camera only, no pose")
    ap.add_argument("--check", action="store_true", help="measure only, save nothing")
    args = ap.parse_args()
    if not args.check and not args.label:
        ap.error("give --label (or use --check)")
    if not args.no_arm and not args.ip:
        ap.error("give the controller IP with --ip or FR5_IP, or use --no-arm")

    sys.path.insert(0, args.node)
    from imx708_cam_node import V4L2Nv12Camera  # noqa: E402

    robot = None
    if not args.no_arm:
        sys.path.insert(0, args.sdk)
        from fairino import Robot  # noqa: E402
        robot = Robot.RPC(args.ip)
        time.sleep(1.0)

    cam = V4L2Nv12Camera(args.device, args.width, args.height)
    try:
        w, h = cam.width, cam.height
        cam.read(timeout=10.0)  # the X5 pipeline needs a moment for the first frame
        t0 = time.monotonic()
        for _ in range(SETTLE_FRAMES):
            cam.read()
        fps = SETTLE_FRAMES / (time.monotonic() - t0)

        before = None
        if robot is not None:
            before = arm_snapshot(robot)
            if before["error"] != [0, 0]:
                print(f"Controller reports error {before['error']}: no image taken.")
                return 2
            if before["motion_done"] != 1 or abs(before["tcp_speed_mm_s"]) > STILL_SPEED_MM_S:
                print(f"Arm is moving ({before['tcp_speed_mm_s']:.2f} mm/s): no image taken.")
                return 2
        frame = cam.read()
        t_frame = time.time()
        after = arm_snapshot(robot) if robot is not None else None

        y = np.frombuffer(frame, np.uint8)[:w * h]
        print(f"Camera {w}x{h} NV12, {fps:.1f} fps, mean brightness {y.mean():.0f}/255")
        if args.check:
            print("Check only: nothing saved.")
            return 0

        if after is not None:
            moved = max(abs(a - b) for a, b in zip(after["tcp_pose"][:3], before["tcp_pose"][:3]))
            if moved > 0.2:
                print(f"Arm moved {moved:.2f} mm during the capture: image discarded.")
                return 2

        os.makedirs(args.out, exist_ok=True)
        base = os.path.join(args.out, args.label)
        if os.path.exists(base + ".jpg"):
            print(f"{base}.jpg exists: choose another label.")
            return 2
        bgr = cv2.cvtColor(np.frombuffer(frame, np.uint8).reshape(h * 3 // 2, w),
                           cv2.COLOR_YUV2BGR_NV12)
        cv2.imwrite(base + ".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
        with open(base + ".nv12", "wb") as f:
            f.write(frame)
        meta = {"label": args.label, "image_time": t_frame, "width": w, "height": h,
                "format": "NV12", "device": args.device, "arm_before": before,
                "arm_after": after}
        with open(base + ".json", "w") as f:
            json.dump(meta, f, indent=1)
        print(f"Saved {base}.jpg/.nv12/.json")
        if after is not None:
            print("Tool pose " + ", ".join(f"{v:.1f}" for v in after["tcp_pose"]))
        return 0
    finally:
        cam.close()
        if robot is not None:
            robot.CloseRPC()


if __name__ == "__main__":
    sys.exit(main())
