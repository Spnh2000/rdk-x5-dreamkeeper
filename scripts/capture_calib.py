#!/usr/bin/env python3
"""Capture ChArUco views with the FR5 flange pose, for lens and hand-eye calibration.

The board lies fixed on the table. The operator moves the arm (teach pendant
or hand guiding) to a new pose and lets go. A view is saved when

  - the arm has stood still for --still seconds without a controller error,
  - the pose is at least --min-move mm or --min-turn deg away from every
    saved pose, and
  - the board is seen with at least --min-corners ChArUco corners.

Per view: <out>/<prefix>_NN.jpg and <prefix>_NN.json (flange pose, tool pose,
joints, tool and work-object numbers, before and after the frame, and the
corner count). The script only reads the arm state; it sends no command to the
arm, the gripper or the controller.

A browser view on --port shows the live image with the detected corners, the
corners of all saved views (so the operator sees which image areas are still
empty) and the count.

Run on the RDK X5 with the camera free (the camera class imports rclpy):
    source /opt/tros/humble/setup.bash
    FR5_IP=<controller ip> python3 capture_calib.py --out ~/calib --count 25
"""
import argparse
import json
import math
import os
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
STALE_S = 0.5        # arm state older than this is not used
RECONNECT_S = 3.0    # reconnect when the state has not changed for this long

# The board used in this project: 5 x 7 squares of 34 mm, 25.5 mm markers,
# dictionary 5x5, ids 0-16, OpenCV layout (black square top left).
BOARD = {"squares": "5x7", "square_mm": 34.0, "marker_mm": 25.5, "dict": "DICT_5X5_50"}


def add_board_args(ap):
    ap.add_argument("--board", default=BOARD["squares"], help="squares in x and y, e.g. 5x7")
    ap.add_argument("--square-mm", type=float, default=BOARD["square_mm"])
    ap.add_argument("--marker-mm", type=float, default=BOARD["marker_mm"])
    ap.add_argument("--dict", default=BOARD["dict"], help="ArUco dictionary name")


def make_board(args):
    """ChArUco board in millimetres from the --board, --square-mm, --marker-mm, --dict args."""
    nx, ny = (int(v) for v in args.board.lower().split("x"))
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict))
    return cv2.aruco.CharucoBoard((nx, ny), args.square_mm, args.marker_mm, d)


def make_detector(board):
    params = cv2.aruco.CharucoParameters()
    params.tryRefineMarkers = True
    return cv2.aruco.CharucoDetector(board, params)


def detect(detector, gray):
    """ChArUco corners (N, 1, 2) float32 and ids (N, 1), or (None, None)."""
    corners, ids, _, _ = detector.detectBoard(gray)
    if ids is None or len(ids) == 0:
        return None, None
    return corners, ids


def pose_delta(a, b):
    """Distance in mm and the largest Euler angle change in deg between two
    poses [x, y, z, rx, ry, rz]. Only a trigger for 'new pose', not a metric."""
    dt = math.dist(a[:3], b[:3])
    dr = max(abs((x - y + 180.0) % 360.0 - 180.0) for x, y in zip(a[3:], b[3:]))
    return dt, dr


class MjpegView:
    """Serves the newest JPEG as an MJPEG stream."""

    def __init__(self, port, stop):
        self.jpg, self.cond = None, threading.Condition()
        view = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                last = None
                try:
                    while not stop.is_set():
                        with view.cond:
                            view.cond.wait_for(lambda: view.jpg is not last or stop.is_set(),
                                               timeout=1.0)
                            jpg = last = view.jpg
                        if jpg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                         b"Content-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self.server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def show(self, bgr):
        ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.cond:
                self.jpg = jpg.tobytes()
                self.cond.notify_all()

    def close(self):
        self.server.shutdown()


def draw(gray_small, corners, saved_corners, lines):
    img = cv2.cvtColor(gray_small, cv2.COLOR_GRAY2BGR)
    for p in saved_corners:          # full-resolution pixels, the view is half size
        cv2.circle(img, (int(p[0] / 2), int(p[1] / 2)), 3, (255, 160, 0), -1)
    if corners is not None:
        for p in corners.reshape(-1, 2):
            cv2.circle(img, (int(p[0]), int(p[1])), 5, (0, 220, 0), 2)
    for i, (text, colour) in enumerate(lines):
        y = 32 + 32 * i
        cv2.putText(img, text, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
        cv2.putText(img, text, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, colour, 2)
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=os.path.expanduser("~/calib"))
    ap.add_argument("--prefix", default="c")
    ap.add_argument("--count", type=int, default=25, help="stop after this many views")
    ap.add_argument("--minutes", type=float, default=45, help="stop after this time")
    ap.add_argument("--still", type=float, default=1.0, help="seconds the arm must stand still")
    ap.add_argument("--min-move", type=float, default=20.0, help="mm from every saved pose")
    ap.add_argument("--min-turn", type=float, default=5.0, help="deg from every saved pose")
    ap.add_argument("--min-corners", type=int, default=10)
    ap.add_argument("--port", type=int, default=8080, help="browser view, 0 = off")
    ap.add_argument("--device", default="/dev/video8")
    ap.add_argument("--width", type=int, default=1920)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--node", default=os.path.join(os.path.dirname(HERE), "ros"),
                    help="folder with imx708_cam_node.py (V4L2 capture class)")
    ap.add_argument("--ip", default=os.environ.get("FR5_IP"))
    ap.add_argument("--sdk", default=os.path.expanduser("~/fairino_sdk"))
    add_board_args(ap)
    args = ap.parse_args()
    if not args.ip:
        ap.error("give the controller IP with --ip or FR5_IP")

    board = make_board(args)
    detector = make_detector(board)
    n_board = (board.getChessboardSize()[0] - 1) * (board.getChessboardSize()[1] - 1)

    sys.path.insert(0, args.node)
    sys.path.insert(0, args.sdk)
    sys.path.insert(0, HERE)
    from imx708_cam_node import V4L2Nv12Camera  # noqa: E402
    from fairino import Robot  # noqa: E402
    from capture_survey import arm_snapshot  # noqa: E402

    stop = threading.Event()

    def on_signal(*_):
        stop.set()
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    robot = Robot.RPC(args.ip)
    time.sleep(1.0)
    os.makedirs(args.out, exist_ok=True)

    # continue an earlier session in the same folder: its poses count as saved
    saved_poses, saved_corners, n = [], [], 0
    for f in sorted(os.listdir(args.out)):
        if f.startswith(args.prefix + "_") and f.endswith(".json"):
            with open(os.path.join(args.out, f)) as fh:
                meta = json.load(fh)
            saved_poses.append(meta["arm_after"]["flange_pose"])
            saved_corners += meta.get("corners_px", [])
            n = max(n, int(f[len(args.prefix) + 1:-5]))
    first = len(saved_poses)

    view = MjpegView(args.port, stop) if args.port else None
    cam = V4L2Nv12Camera(args.device, args.width, args.height)
    w, h = cam.width, cam.height
    try:
        cam.read(timeout=10.0)
        for _ in range(30):          # let auto exposure settle
            cam.read()
        ref, still_since = None, time.monotonic()
        clock, clock_at = None, time.monotonic()   # controller clock: detects a stale stream
        t_end = time.monotonic() + 60 * args.minutes
        last_view = 0.0
        print(f"Watching: {n_board} corners on the board, {first} views already in {args.out}. "
              f"Move the arm to a new pose and let go; {args.count} views to go.", flush=True)
        while len(saved_poses) - first < args.count and time.monotonic() < t_end \
                and not stop.is_set():
            frame = cam.read()
            now = time.monotonic()
            arm = arm_snapshot(robot)
            if arm["robot_time_ms"] != clock:
                clock, clock_at = arm["robot_time_ms"], now
            fresh = now - clock_at < STALE_S
            if now - clock_at > RECONNECT_S:
                # the SDK's state stream stopped updating (seen after a controller
                # alarm): open a new read-only connection
                print("  arm state not updating: reconnecting", flush=True)
                try:
                    robot.CloseRPC()
                except Exception as e:  # noqa: BLE001
                    print(f"  close failed: {e}", flush=True)
                robot = Robot.RPC(args.ip)
                time.sleep(1.0)
                clock, clock_at = None, time.monotonic()
                continue
            pose = arm["flange_pose"]
            if ref is None or max(a - b for a, b in zip(pose_delta(pose, ref), (0.2, 0.1))) > 0:
                ref, still_since = pose, now
            gray = np.frombuffer(frame, np.uint8)[:w * h].reshape(h, w)
            small = cv2.resize(gray, (w // 2, h // 2), interpolation=cv2.INTER_AREA)
            corners, ids = detect(detector, small)
            k = 0 if ids is None else len(ids)
            nearest = min((pose_delta(pose, p) for p in saved_poses),
                          key=lambda d: d[0] / args.min_move + d[1] / args.min_turn,
                          default=None)
            is_new = nearest is None or nearest[0] >= args.min_move or nearest[1] >= args.min_turn
            ok_arm = fresh and arm["error"] == [0, 0]
            still = ok_arm and arm["motion_done"] == 1 \
                and abs(arm["tcp_speed_mm_s"]) < 0.5 and now - still_since >= args.still

            status = None
            if still and is_new and k >= args.min_corners:
                full, full_ids = detect(detector, gray)
                after = arm_snapshot(robot)
                moved = pose_delta(after["flange_pose"], pose)
                if full_ids is None or len(full_ids) < args.min_corners:
                    status = "board lost at full resolution: waiting"
                elif after["robot_time_ms"] == arm["robot_time_ms"] or after["error"] != [0, 0]:
                    status = "arm state not confirmed after the frame: waiting"
                elif moved[0] > 0.2 or moved[1] > 0.1:
                    status = "arm moved during the frame: waiting"
                    ref, still_since = after["flange_pose"], now
                else:
                    n += 1
                    base = os.path.join(args.out, f"{args.prefix}_{n:02d}")
                    bgr = cv2.cvtColor(np.frombuffer(frame, np.uint8).reshape(h * 3 // 2, w),
                                       cv2.COLOR_YUV2BGR_NV12)
                    cv2.imwrite(base + ".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
                    pts = full.reshape(-1, 2)
                    meta = {"label": os.path.basename(base), "width": w, "height": h,
                            "board": {"squares": args.board, "square_mm": args.square_mm,
                                      "marker_mm": args.marker_mm, "dict": args.dict},
                            "corners": len(full_ids),
                            "corners_px": [[round(float(x), 1), round(float(y), 1)]
                                           for x, y in pts],
                            "arm_before": arm, "arm_after": after}
                    with open(base + ".json", "w") as f:
                        json.dump(meta, f, indent=1)
                    saved_poses.append(pose)
                    saved_corners += meta["corners_px"]
                    print(f"  [{len(saved_poses) - first}/{args.count}] {os.path.basename(base)}: "
                          f"{len(full_ids)}/{n_board} corners, flange "
                          + ", ".join(f"{v:.1f}" for v in pose), flush=True)
                    is_new = False

            if view is not None and now - last_view > 0.2:
                last_view = now
                lines = [(f"saved {len(saved_poses)} ({len(saved_poses) - first}/{args.count} "
                          f"this run)   corners {k}/{n_board}", (255, 255, 255))]
                if status:
                    lines.append((status, (0, 200, 255)))
                elif not fresh:
                    lines.append(("arm state not updating: not saving", (0, 0, 255)))
                elif not ok_arm:
                    lines.append((f"arm error {arm['error']}: not saving (clear it on the "
                                  "pendant)", (0, 0, 255)))
                elif not still:
                    lines.append(("arm moving", (0, 200, 255)))
                elif not is_new:
                    lines.append((f"pose already saved: move {args.min_move:.0f} mm "
                                  f"or turn {args.min_turn:.0f} deg", (0, 200, 255)))
                elif k < args.min_corners:
                    lines.append((f"board not seen ({k} corners, need {args.min_corners})",
                                  (0, 200, 255)))
                view.show(draw(small, corners, saved_corners, lines))
        print(f"Done: {len(saved_poses) - first} views saved this run, "
              f"{len(saved_poses)} in {args.out}", flush=True)
        return 0
    finally:
        stop.set()
        cam.close()
        if view is not None:
            view.close()
        robot.CloseRPC()


if __name__ == "__main__":
    sys.exit(main())
