#!/usr/bin/env python3
"""Live test of the segmentation model: IMX708 -> letterbox -> BPU -> CPU decode.

Every camera frame goes through the same steps the sorter will use: V4L2 NV12
frame, letterbox to 640x640, YOLOv8n-seg on the BPU, decode with masks, then
outline and grasp rectangle per object (test_seg_offline.py). Every 5 s it
prints the frame rate, time per step and what is seen; at the end a summary:
  - frame rate and dropped frames (from the V4L2 sequence numbers);
  - time per step, mean and 95th percentile;
  - latency from the driver's timestamp of a frame to its finished result;
  - stability: for each saved still scene, the share of frames during the
    still period that saw exactly the same set of objects.
A browser view with the masks (MJPEG) runs on http://<board>:<port>/
(--port 0 turns it off). With --snap-dir, a raw and an annotated picture plus
a JSON with the detections are saved each time the scene has been still for
--still seconds and differs from the last saved one (hands are not saved, as
long as they are out of view while the scene is still).

Run on the RDK X5 with the camera node stopped (only one program may open
/dev/video8); stop with Ctrl+C or SIGTERM:
    source /opt/tros/humble/setup.bash
    python3 test_seg_live.py --model ~/models/sorter_v1.bin --classes sorter \\
        --seconds 600 --snap-dir ~/live_test
"""
import argparse
import collections
import fcntl
import json
import os
import queue
import select
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_seg_offline as seg  # noqa: E402

V4L2_BUF_FLAG_TIMESTAMP_MASK = 0xE000
V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC = 0x2000
V4L2_BUF_FLAG_TSTAMP_SRC_SOE = 0x10000
SMALL = (160, 90)           # motion is measured on a downscaled luma image
SAMPLE_S = 0.2              # time between compared luma images
VIEW_FPS = 10               # browser view frame rate (CPU budget)
STEPS = ("wait", "letterbox", "bpu", "decode", "latency")

stop = threading.Event()


def timed_read(cam, dqbuf, qbuf, timeout=2.0):
    """V4L2Nv12Camera.read() plus the driver timestamp (s), sequence number
    and buffer flags of the frame."""
    r, _, _ = select.select([cam.fd], [], [], timeout)
    if not r:
        raise TimeoutError("no frame from camera within %.1f s" % timeout)
    buf = cam._buf()
    fcntl.ioctl(cam.fd, dqbuf, buf)
    try:
        m = cam.maps[buf.index]
        w, h, s = cam.width, cam.height, cam.stride
        if s == w:
            data = m[:w * h * 3 // 2]
        else:
            data = b"".join(m[r * s:r * s + w] for r in range(h * 3 // 2))
    finally:
        fcntl.ioctl(cam.fd, qbuf, buf)
    ts = buf.timestamp.tv_sec + buf.timestamp.tv_usec * 1e-6
    return data, ts, buf.sequence, buf.flags


def draw(bgr, objs, f, dx=0, dy=0):
    """Outlines, grasp rectangles and labels; f scales original-image pixels
    to bgr pixels, (dx, dy) shifts them."""
    for d, g in objs:
        colour = seg.COLOURS[seg.names.index(d["cls"]) % len(seg.COLOURS)]
        c = (g["contour"] * f + (dx, dy)).astype(np.int32)
        cv2.drawContours(bgr, [c], -1, colour, 2)
        (cx, cy), (rw, rh), ang = g["rect"]
        box = cv2.boxPoints(((cx * f + dx, cy * f + dy), (rw * f, rh * f), ang))
        cv2.polylines(bgr, [box.astype(np.int32)], True, colour, 1)
        cv2.putText(bgr, f"{d['cls']} {d['conf']:.2f}", (int(cx * f + dx), int(cy * f + dy)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5 * max(f * 3, 1), colour, 2)
    return bgr


class Viewer:
    """MJPEG view: the main loop offers the letterboxed frame and objects, a
    thread renders at most VIEW_FPS pictures, the HTTP server streams the
    newest one."""

    def __init__(self, port, lb, scale):
        self.lb, self.scale = lb, scale
        self.on_frame = None                    # called with each picture (JPEG bytes)
        self.slot, self.slot_lock = None, threading.Lock()
        self.jpg, self.cond = None, threading.Condition()
        threading.Thread(target=self._render, daemon=True).start()
        viewer = self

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
                        with viewer.cond:
                            viewer.cond.wait_for(lambda: viewer.jpg is not last or stop.is_set(),
                                                 timeout=1.0)
                            jpg = last = viewer.jpg
                        if jpg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                         b"Content-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self.server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def offer(self, letterboxed, objs, text):
        with self.slot_lock:
            self.slot = (letterboxed.copy(), objs, text)

    def _render(self):
        lb, size = self.lb, self.lb.size
        while not stop.is_set():
            time.sleep(1 / VIEW_FPS)
            with self.slot_lock:
                item, self.slot = self.slot, None
            if item is None:
                continue
            nv12, objs, text = item
            bgr = cv2.cvtColor(nv12.reshape(size * 3 // 2, size), cv2.COLOR_YUV2BGR_NV12)
            bgr = np.ascontiguousarray(bgr[lb.top:lb.top + lb.nh, lb.left:lb.left + lb.nw])
            bgr = cv2.resize(bgr, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_LINEAR)
            draw(bgr, objs, self.scale * 1.5)
            cv2.putText(bgr, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok and self.on_frame is not None:   # e.g. a ROS image for RViz
                self.on_frame(jpg)
            if ok:
                with self.cond:
                    self.jpg = jpg.tobytes()
                    self.cond.notify_all()


def saver(q, out_dir, w, h):
    """Writes snapshots handed over by the main loop (keeps it fast)."""
    while True:
        item = q.get()
        if item is None:
            return
        name, frame, objs, info = item
        bgr = cv2.cvtColor(np.frombuffer(frame, np.uint8).reshape(h * 3 // 2, w),
                           cv2.COLOR_YUV2BGR_NV12)
        base = os.path.join(out_dir, name)
        cv2.imwrite(base + ".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
        cv2.imwrite(base + "_seg.jpg", draw(bgr, objs, 1.0), [cv2.IMWRITE_JPEG_QUALITY, 85])
        with open(base + ".json", "w") as f:
            json.dump(info, f, indent=1)


def stats(v):
    v = np.asarray(v) * 1000
    return f"{v.mean():6.1f} ms (p95 {np.percentile(v, 95):6.1f})" if len(v) else "   n/a"


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--model", default=seg.MODEL)
    ap.add_argument("--classes", default="coco", help="coco, sorter, or a comma-separated list")
    ap.add_argument("--conf", type=float, default=0.5)
    ap.add_argument("--iou", type=float, default=0.5)
    ap.add_argument("--seconds", type=float, default=300)
    ap.add_argument("--port", type=int, default=8080, help="browser view port, 0 = off")
    ap.add_argument("--snap-dir", default=None, help="save still scenes here")
    ap.add_argument("--snaps", type=int, default=50, help="stop after this many snapshots")
    ap.add_argument("--still", type=float, default=1.5)
    ap.add_argument("--motion", type=float, default=2.0)
    ap.add_argument("--change", type=float, default=2.5)
    ap.add_argument("--device", default="/dev/video8")
    ap.add_argument("--width", type=int, default=1920)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--node", default=os.path.expanduser("~/imx708_ros"))
    args = ap.parse_args()
    seg.names = seg.CLASS_SETS.get(args.classes) or tuple(args.classes.split(","))
    sys.path.insert(0, args.node)
    from imx708_cam_node import (V4L2Nv12Camera, Nv12Letterbox,  # noqa: E402
                                 VIDIOC_DQBUF, VIDIOC_QBUF)
    from hobot_dnn import pyeasy_dnn as dnn  # noqa: E402
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.set())

    model = dnn.load(args.model)[0]
    cam = V4L2Nv12Camera(args.device, args.width, args.height)
    w, h = cam.width, cam.height
    lb = Nv12Letterbox(w, h, seg.SIZE)
    roi = (lb.left, lb.top, lb.left + lb.nw, lb.top + lb.nh)
    scale = lb.nw / w
    viewer = Viewer(args.port, lb, scale) if args.port else None
    snap_q, snap_thread, snaps = None, None, []
    if args.snap_dir:
        os.makedirs(args.snap_dir, exist_ok=True)
        snap_q = queue.Queue(maxsize=4)
        snap_thread = threading.Thread(target=saver, args=(snap_q, args.snap_dir, w, h))
        snap_thread.start()

    times = {k: [] for k in STEPS}
    n, dropped, last_seq, flags0 = 0, 0, None, None
    history = collections.deque()               # (time, set of classes) per frame
    seen_total = collections.Counter()
    prev_small, t_sample, still_since, last_shot = None, 0.0, time.monotonic(), None
    try:
        for _ in range(30):                     # auto exposure settles
            timed_read(cam, VIDIOC_DQBUF, VIDIOC_QBUF, timeout=10.0)
        print(f"camera {w}x{h}, model {os.path.basename(args.model)}, classes {seg.names}, "
              f"conf {args.conf}" + (f", view on port {args.port}" if viewer else ""), flush=True)
        t_start = t_report = time.monotonic()
        n_report = 0
        while not stop.is_set() and time.monotonic() - t_start < args.seconds:
            t0 = time.monotonic()
            frame, ts, seq, flags = timed_read(cam, VIDIOC_DQBUF, VIDIOC_QBUF)
            t1 = time.monotonic()
            inp = lb(frame)
            t2 = time.monotonic()
            outputs = model.forward(inp)
            t3 = time.monotonic()
            heads, proto = seg.split_outputs(outputs)
            dets = seg.decode(heads, proto, args.conf, args.iou, roi=roi)
            objs = [(d, g) for d in dets
                    if (g := seg.grasp_info(d, lb.left, lb.top, scale)) is not None]
            t4 = time.monotonic()

            if flags0 is None:
                flags0 = flags
            if last_seq is not None and seq > last_seq + 1:
                dropped += seq - last_seq - 1
            last_seq = seq
            for k, v in zip(STEPS, (t1 - t0, t2 - t1, t3 - t2, t4 - t3, t4 - ts)):
                times[k].append(v)
            n += 1
            sig = tuple(sorted(d["cls"] for d, _ in objs))
            seen_total.update(sig)
            history.append((t4, sig))
            while history and history[0][0] < t4 - 30:
                history.popleft()

            now = t4
            if now - t_report >= 5.0:
                fps = (n - n_report) / (now - t_report)
                print(f"{now - t_start:5.0f} s  {fps:5.1f} fps  bpu {np.mean(times['bpu'][-50:])*1000:4.1f} ms"
                      f"  decode {np.mean(times['decode'][-50:])*1000:4.1f} ms  latency "
                      f"{np.mean(times['latency'][-50:])*1000:5.1f} ms  dropped {dropped}  sees: "
                      f"{', '.join(sig) or '-'}", flush=True)
                t_report, n_report = now, n
            if viewer:
                fps_txt = f"{len(times['bpu']) / max(now - t_start, 1e-3):.0f} fps"
                viewer.offer(inp, objs, f"{fps_txt}  bpu {(t3 - t2)*1000:.1f} ms  "
                                        f"decode {(t4 - t3)*1000:.1f} ms")

            if snap_q is None or now - t_sample < SAMPLE_S:
                continue
            t_sample = now
            y = lb.y_out[lb.top:lb.top + lb.nh, lb.left:lb.left + lb.nw]
            small = cv2.GaussianBlur(cv2.resize(y, SMALL, interpolation=cv2.INTER_AREA),
                                     (5, 5), 0).astype(np.int16)
            if prev_small is not None and np.abs(small - prev_small).mean() > args.motion:
                still_since = now
            prev_small = small
            if now - still_since < args.still:
                continue
            if last_shot is not None and np.abs(small - last_shot).mean() < args.change:
                continue
            window = [s for t, s in history if t >= still_since]
            same = sum(s == sig for s in window) / max(len(window), 1)
            name = f"live_{len(snaps) + 1:03d}"
            info = {"name": name, "time": time.time(), "frames_in_still_window": len(window),
                    "same_objects_share": round(same, 3),
                    "objects": [{"cls": d["cls"], "conf": round(d["conf"], 3),
                                 "centre_px": [round(v, 1) for v in g["centre"]],
                                 "length_px": round(g["length"], 1), "width_px": round(g["width"], 1),
                                 "grasp_angle_deg": round(g["angle"], 1),
                                 "area_px": round(g["area"])} for d, g in objs]}
            snaps.append(info)
            last_shot = small
            print(f"  snapshot {name}: {len(objs)} objects ({', '.join(sig) or '-'}), same set in "
                  f"{same:.0%} of {len(window)} still frames", flush=True)
            try:
                snap_q.put_nowait((name, bytes(frame), objs, info))
            except queue.Full:
                print("  (snapshot writer busy, picture skipped)", flush=True)
            if len(snaps) >= args.snaps:
                break
    finally:
        stop.set()
        cam.close()
        if snap_q is not None:
            snap_q.put(None)
            snap_thread.join()

    if not n:
        return 1
    elapsed = time.monotonic() - t_start
    clock = {0x2000: "monotonic", 0x4000: "copy", 0: "unknown"}.get(
        (flags0 or 0) & V4L2_BUF_FLAG_TIMESTAMP_MASK, "other")
    src = "start of exposure" if (flags0 or 0) & V4L2_BUF_FLAG_TSTAMP_SRC_SOE else "end of frame"
    lat = np.asarray(times["latency"])
    lat_ok = clock == "monotonic" and len(lat) and 0 < np.median(lat) < 1.0
    summary = [
        f"{n} frames in {elapsed:.1f} s = {n / elapsed:.1f} fps, dropped frames {dropped}",
        f"camera wait   {stats(times['wait'])}",
        f"letterbox     {stats(times['letterbox'])}",
        f"BPU forward   {stats(times['bpu'])}",
        f"CPU decode    {stats(times['decode'])}  (masks, outlines, grasp rectangles)",
        f"latency       {stats(lat) if lat_ok else 'n/a'}  (driver timestamp -> result; "
        f"clock {clock}, stamped at {src})",
        f"objects seen per frame: " + ", ".join(f"{k} {v / n:.2f}" for k, v in seen_total.items()),
    ]
    if snaps:
        shares = [s["same_objects_share"] for s in snaps]
        summary.append(f"{len(snaps)} still scenes: same set of objects in {np.mean(shares):.1%} of "
                       f"still frames on average (lowest {min(shares):.1%})")
    print("\n" + "\n".join(summary))
    if args.snap_dir:
        with open(os.path.join(args.snap_dir, "summary.json"), "w") as f:
            json.dump({"summary": summary, "snapshots": snaps}, f, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
