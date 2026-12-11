#!/usr/bin/env python3
"""Collect training images automatically while objects are rearranged.

The camera stays open. A frame is saved when the scene has been still for
--still seconds (nothing moving, e.g. hands out of view) and differs from the
last saved frame by more than --change (objects were moved). So the operator
rearranges the objects, steps back, and the picture is taken; nobody has to
press a key. Review the images afterwards and delete any that show a hand.

Per image: <out>/<prefix>_NNN.jpg and, unless --no-arm, <prefix>_NNN.json with
the arm pose (read only; a frame is skipped while the arm moves).

Run on the RDK X5 (the camera class imports rclpy), with the camera node stopped:
    source /opt/tros/humble/setup.bash
    FR5_IP=<controller ip> python3 capture_dataset.py --prefix p1 --count 40
"""
import argparse
import json
import os
import sys
import time

import cv2
import numpy as np

SMALL = (160, 90)          # motion is measured on a downscaled luma image
SAMPLE_S = 0.2             # time between compared frames


def small_luma(frame, w, h):
    y = np.frombuffer(frame, np.uint8)[:w * h].reshape(h, w)
    return cv2.GaussianBlur(cv2.resize(y, SMALL, interpolation=cv2.INTER_AREA), (5, 5), 0)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--prefix", required=True, help="file name prefix, e.g. p1 for arm pose 1")
    ap.add_argument("--count", type=int, default=40, help="stop after this many images")
    ap.add_argument("--minutes", type=float, default=30, help="stop after this time")
    ap.add_argument("--still", type=float, default=1.5, help="seconds without motion before a shot")
    ap.add_argument("--motion", type=float, default=2.0, help="mean grey-level change that counts as motion")
    ap.add_argument("--change", type=float, default=4.0, help="mean change versus the last shot needed for a new one")
    ap.add_argument("--out", default=os.path.expanduser("~/dataset"))
    ap.add_argument("--device", default="/dev/video8")
    ap.add_argument("--width", type=int, default=1920)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--node", default=os.path.expanduser("~/imx708_ros"))
    ap.add_argument("--ip", default=os.environ.get("FR5_IP"))
    ap.add_argument("--sdk", default=os.path.expanduser("~/fairino_sdk"))
    ap.add_argument("--no-arm", action="store_true")
    args = ap.parse_args()
    if not args.no_arm and not args.ip:
        ap.error("give the controller IP with --ip or FR5_IP, or use --no-arm")

    sys.path.insert(0, args.node)
    from imx708_cam_node import V4L2Nv12Camera  # noqa: E402
    robot = None
    if not args.no_arm:
        sys.path.insert(0, args.sdk)
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from fairino import Robot  # noqa: E402
        from capture_survey import arm_snapshot  # noqa: E402
        robot = Robot.RPC(args.ip)
        time.sleep(1.0)

    os.makedirs(args.out, exist_ok=True)
    n = len([f for f in os.listdir(args.out) if f.startswith(args.prefix + "_") and f.endswith(".jpg")])
    saved = 0
    cam = V4L2Nv12Camera(args.device, args.width, args.height)
    try:
        w, h = cam.width, cam.height
        cam.read(timeout=10.0)
        for _ in range(30):          # let auto exposure settle
            cam.read()
        prev, last_shot, still_since = None, None, time.monotonic()
        t_end = time.monotonic() + 60 * args.minutes
        print(f"Watching. Rearrange the objects and step back; a shot is taken after "
              f"{args.still} s of stillness. {args.count} images to go.", flush=True)
        while saved < args.count and time.monotonic() < t_end:
            frame = cam.read()
            now = time.monotonic()
            cur = small_luma(frame, w, h)
            if prev is not None:
                if np.abs(cur.astype(np.int16) - prev).mean() > args.motion:
                    still_since = now
            prev = cur.astype(np.int16)
            if now - still_since < args.still:
                time.sleep(SAMPLE_S)
                continue
            if last_shot is not None and np.abs(prev - last_shot).mean() < args.change:
                time.sleep(SAMPLE_S)
                continue
            pose = None
            if robot is not None:
                pose = arm_snapshot(robot)
                if pose["error"] != [0, 0] or pose["motion_done"] != 1 \
                        or abs(pose["tcp_speed_mm_s"]) > 0.5:
                    print(f"  arm not still or error {pose['error']}: waiting", flush=True)
                    time.sleep(1.0)
                    continue
            n += 1
            saved += 1
            base = os.path.join(args.out, f"{args.prefix}_{n:03d}")
            bgr = cv2.cvtColor(np.frombuffer(frame, np.uint8).reshape(h * 3 // 2, w),
                               cv2.COLOR_YUV2BGR_NV12)
            cv2.imwrite(base + ".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
            with open(base + ".json", "w") as f:
                json.dump({"label": os.path.basename(base), "image_time": time.time(),
                           "width": w, "height": h, "arm": pose}, f, indent=1)
            last_shot = prev.copy()
            print(f"  [{saved}/{args.count}] saved {os.path.basename(base)}.jpg "
                  f"(brightness {cur.mean():.0f})", flush=True)
        print(f"Done: {saved} images in {args.out}")
        return 0
    finally:
        cam.close()
        if robot is not None:
            robot.CloseRPC()


if __name__ == "__main__":
    sys.exit(main())
