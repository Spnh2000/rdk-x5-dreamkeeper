#!/usr/bin/env python3
"""ROS 2 segmenter: the sorter model on the BPU and its decoding on the CPU, in parallel.

/image_yolo (640x640 NV12, letterboxed by imx708_cam) -> YOLOv8n-seg on the
BPU -> boxes, masks, outlines and grasp rectangles -> /perception/detections
(ai_msgs/PerceptionTargets, in original camera pixels).

Two workloads run at the same time on different hardware, in two processes:
  BPU stage (node "segmenter", this process): newest frame -> model.forward()
      -> the frame and the raw outputs are copied into a shared-memory slot;
  CPU stage (node "segmenter_decode", worker process): decodes the slot,
      publishes the detections, serves the browser view, logs statistics.
While the CPU decodes frame N, the BPU already runs frame N+1. Processes, not
threads: forward() holds Python's GIL for its whole run (measured: a second
thread runs at 9 % of its speed meanwhile), and any Python work next to it
(building messages, the view) stretched the BPU stage from 8 to 45 ms.

Each message keeps the camera node's header stamp (taken when the frame was
dequeued from V4L2) and lists every step in perfs[]: receive, wait, bpu, copy,
handover, decode, total (camera stamp -> publish). Every 5 s the decode node
logs frame rate, step times, latency and the overlap: the share of decode time
during which the BPU was busy with the next frame.

Target per object: type = class, rois[0] = box, points[0] = outline (type
"contour", simplified to 1 % of its perimeter, the banana to 2 px), attributes conf, centre_x, centre_y, length_px, width_px,
angle_deg (grasp across the short side), area_px, mean_y (mean brightness
inside the mask, 0-255); cups also body_x, body_y,
body_r (largest circle inside the mask: the mug body without its handle).

Parameters: model, classes (sorter), conf (0.5), iou (0.5), image_topic
(/image_yolo), det_topic (/perception/detections), camera_width and
camera_height (frame size imx708_cam letterboxes, 1920x1080), view_port (8080,
browser view with outlines, 0 = off; the same JPEG also goes to view_topic,
/sorter/view/compressed, sensor_msgs/CompressedImage 960x540 at view_hz 5, for
RViz: a raw 640x360 image cost the decode process enough to reach only 1.4 Hz),
seg_dir (folder with test_seg_offline.py
and test_seg_live.py; default ../scripts).

Run on the RDK X5 (normally via sorter.launch.py):
    source /opt/tros/humble/setup.bash
    python3 segmenter_node.py --ros-args -p model:=$HOME/models/sorter_v3.bin
"""
import collections
import multiprocessing as mp
import os
import queue
import signal
import sys
import threading
import time
from multiprocessing import shared_memory
from types import SimpleNamespace

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SLOTS = 3          # shared-memory slots: one on the BPU, one in decode, one spare
ALIGN = 64
REPORT_S = 5.0
FRAME = ("frame",)
PROTO = ("proto",)


def geometry(width, height, size):
    """Placement of the camera picture in the letterboxed input, exactly as
    imx708_cam_node.Nv12Letterbox does it; scale = input px per camera px."""
    s = min(size / width, size / height)
    nw, nh = max(2, int(width * s) // 2 * 2), max(2, int(height * s) // 2 * 2)
    return SimpleNamespace(size=size, nw=nw, nh=nh, left=(size - nw) // 4 * 2,
                           top=(size - nh) // 4 * 2, scale=nw / width)


def raw_arrays(heads, proto):
    """Raw model outputs by key: (stride, role) and ("proto",)."""
    arrays = {(s, r): a for s in heads for r, (a, _) in heads[s].items()}
    arrays[PROTO] = proto[0]
    return arrays


def slot_layout(arrays, frame_bytes):
    """Where everything lives in a slot: (key, shape, dtype, offset), plus the
    slot size. The letterboxed frame travels along for the browser view."""
    items = sorted(arrays.items(), key=lambda kv: str(kv[0]))
    items.append((FRAME, np.empty(frame_bytes, np.uint8)))
    layout, off = [], 0
    for key, a in items:
        layout.append((key, a.shape, a.dtype.str, off))
        off += -(-a.nbytes // ALIGN) * ALIGN
    return layout, off


def slot_views(buf, layout):
    return {key: np.ndarray(shape, np.dtype(dt), buffer=buf, offset=off)
            for key, shape, dt, off in layout}


def as_heads(views, scales):
    """Shared-memory views in the (heads, proto) form decode() takes."""
    heads = collections.defaultdict(dict)
    for key, v in views.items():
        if key not in (PROTO, FRAME):
            heads[key[0]][key[1]] = (v, scales[key])
    return dict(heads), (views[PROTO], scales[PROTO])


def mean_luma(luma, d):
    """Mean brightness (0-255) of the letterboxed frame inside the detection's
    mask: tells the white mug (95 mm) from the dark ones (70 mm)."""
    x, y = d["mask_xy"]
    m = d["mask"]
    region = luma[y:y + m.shape[0], x:x + m.shape[1]]
    sel = m[:region.shape[0], :region.shape[1]] > 0
    return float(region[sel].mean()) if sel.any() else -1.0


def describe(seg, d, geo):
    """One detection in camera pixels: box, simplified outline, grasp
    rectangle; for cups also the largest inscribed circle (mug body)."""
    g = seg.grasp_info(d, geo.left, geo.top, geo.scale)
    if g is None:
        return None
    x0, y0, x1, y1 = d["box"]
    box = [(x0 - geo.left) / geo.scale, (y0 - geo.top) / geo.scale,
           (x1 - geo.left) / geo.scale, (y1 - geo.top) / geo.scale]
    c = g["contour"]
    o = {"cls": d["cls"], "conf": d["conf"], "box": box,
         "contour": cv2.approxPolyDP(c, 1.5, True).reshape(-1, 2),          # browser view
         # published outline: 1 % of the perimeter, ~10-15 points per object;
         # every point is a Python object to build and parse (~20 us each on the A55).
         # The banana gets 2 px: the sorter looks for its stalk in the outline.
         "outline": cv2.approxPolyDP(c, 2.0 if d["cls"] == "banana" else
                                     0.01 * cv2.arcLength(c, True), True).reshape(-1, 2),
         "rect": g["rect"], "centre": g["centre"], "length": g["length"],
         "width": g["width"], "angle": g["angle"], "area": g["area"],
         "mean_y": d.get("mean_y", -1.0)}
    if d["cls"] == "cup":
        dist = cv2.distanceTransform(d["mask"], cv2.DIST_L2, 5)
        _, r, _, (mx, my) = cv2.minMaxLoc(dist)
        x, y = d["mask_xy"]
        o["body"] = ((x + mx - geo.left) / geo.scale, (y + my - geo.top) / geo.scale,
                     r / geo.scale)
    return o


def overlap(spans, others):
    """Total time of spans that lies inside any of others (both lists of (t0, t1))."""
    total = 0.0
    for a0, a1 in spans:
        for b0, b1 in others:
            total += max(0.0, min(a1, b1) - max(a0, b0))
    return total


# ---- CPU stage: worker process ---------------------------------------------------

class Decoder:
    """Decodes slots, publishes detections, view and statistics (own ROS node)."""

    def __init__(self, cfg, free):
        import rclpy
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from ai_msgs.msg import Attribute, PerceptionTargets, Perf, Point, Roi, Target
        from builtin_interfaces.msg import Time
        from geometry_msgs.msg import Point32
        from sensor_msgs.msg import RegionOfInterest
        self.m = SimpleNamespace(Attribute=Attribute, PerceptionTargets=PerceptionTargets,
                                 Perf=Perf, Point=Point, Roi=Roi, Target=Target, Time=Time,
                                 Point32=Point32, RegionOfInterest=RegionOfInterest)
        sys.path.insert(0, cfg.seg_dir)
        import test_seg_offline as seg
        seg.names = tuple(cfg.names)
        self.seg, self.cfg, self.free, self.geo = seg, cfg, free, cfg.geo
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.rclpy = rclpy
        self.node = Node("segmenter_decode")
        self.log = self.node.get_logger()
        self.pub = self.node.create_publisher(PerceptionTargets, cfg.det_topic, 10)
        self.shms = [shared_memory.SharedMemory(name=n) for n in cfg.shm_names]
        self.views = [slot_views(s.buf, cfg.layout) for s in self.shms]
        self.slots = [as_heads(v, cfg.scales) for v in self.views]
        self.roi = (self.geo.left, self.geo.top, self.geo.left + self.geo.nw,
                    self.geo.top + self.geo.nh)
        self.viewer = None
        if cfg.view_port:
            import test_seg_live as live
            self.live = live
            self.viewer = live.Viewer(cfg.view_port, self.geo, self.geo.scale)
            from sensor_msgs.msg import CompressedImage
            self.CompressedImage = CompressedImage
            self.pub_view = self.node.create_publisher(CompressedImage, cfg.view_topic, 2)
            self.t_view = 0.0
            self.viewer.on_frame = self.publish_view
        self.win = collections.defaultdict(list)
        self.t_report, self.counts0 = time.monotonic(), None

    def publish_view(self, jpg):
        """The browser view's JPEG (with outlines) as a ROS CompressedImage, view_hz."""
        now = time.monotonic()
        if now - self.t_view < 1.0 / self.cfg.view_hz or not self.pub_view.get_subscription_count():
            return
        self.t_view = now
        msg = self.CompressedImage()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "camera"
        msg.format = "jpeg"
        msg.data = jpg.tobytes()
        self.pub_view.publish(msg)

    def handle(self, slot, meta):
        d0 = time.monotonic()
        dets = self.seg.decode(*self.slots[slot], self.cfg.conf, self.cfg.iou, roi=self.roi)
        luma = self.views[slot][FRAME][:self.seg.SIZE * self.seg.SIZE].reshape(
            self.seg.SIZE, self.seg.SIZE)
        for d in dets:
            d["mean_y"] = mean_luma(luma, d)
        frame = self.views[slot][FRAME].copy() if self.viewer else None
        self.free.put(slot)                 # detections hold their own arrays now
        objs = [o for d in dets if (o := describe(self.seg, d, self.geo)) is not None]
        d1 = time.monotonic()
        msg = self.make_msg(meta, objs, d0, d1)
        self.pub.publish(msg)
        self.collect(meta, msg, d0, d1)
        if self.viewer:
            self.viewer.offer(frame, [(o, o) for o in objs], "%.0f fps  bpu %.1f ms  decode %.1f ms  "
                              "latency %.0f ms" % (msg.fps, (meta["bpu1"] - meta["bpu0"]) * 1e3,
                                                   (d1 - d0) * 1e3, msg.perfs[-1].time_ms_duration))

    def make_msg(self, meta, objs, d0, d1):
        m = self.m
        t_pub = time.monotonic()
        to_ns = lambda t: meta["recv_ns"] + int((t - meta["recv"]) * 1e9)  # noqa: E731
        stamp = lambda ns: m.Time(sec=ns // 10**9, nanosec=ns % 10**9)  # noqa: E731
        out = m.PerceptionTargets()
        out.header.stamp = stamp(meta["stamp_ns"])
        out.header.frame_id = "camera"
        out.fps = int(round(len(self.win["done"]) / max(t_pub - self.t_report, 1e-3)))
        cam = meta["stamp_ns"]
        steps = (("receive", cam, to_ns(meta["recv"])),
                 ("wait", to_ns(meta["recv"]), to_ns(meta["bpu0"])),
                 ("bpu", to_ns(meta["bpu0"]), to_ns(meta["bpu1"])),
                 ("copy", to_ns(meta["bpu1"]), to_ns(meta["copy1"])),
                 ("handover", to_ns(meta["copy1"]), to_ns(d0)),
                 ("decode", to_ns(d0), to_ns(d1)),
                 ("total", cam, to_ns(t_pub)))
        out.perfs = [m.Perf(type=n, stamp_start=stamp(a), stamp_end=stamp(b),
                            time_ms_duration=(b - a) / 1e6) for n, a, b in steps]
        W, H = self.geo.nw / self.geo.scale, self.geo.nh / self.geo.scale
        for o in objs:
            t = m.Target(type=o["cls"])
            x0, y0 = max(0.0, o["box"][0]), max(0.0, o["box"][1])
            x1, y1 = min(W, o["box"][2]), min(H, o["box"][3])
            t.rois = [m.Roi(type=o["cls"], confidence=float(o["conf"]), rect=m.RegionOfInterest(
                x_offset=int(x0), y_offset=int(y0), width=int(x1 - x0), height=int(y1 - y0)))]
            t.points = [m.Point(type="contour", point=[
                m.Point32(x=float(x), y=float(y), z=0.0) for x, y in o["outline"]])]
            attrs = {"conf": o["conf"], "centre_x": o["centre"][0], "centre_y": o["centre"][1],
                     "length_px": o["length"], "width_px": o["width"], "angle_deg": o["angle"],
                     "area_px": o["area"], "mean_y": o["mean_y"]}
            if "body" in o:
                attrs.update(body_x=o["body"][0], body_y=o["body"][1], body_r=o["body"][2])
            t.attributes = [m.Attribute(type=k, value=float(v), confidence=float(o["conf"]))
                            for k, v in attrs.items()]
            out.targets.append(t)
        return out

    def collect(self, meta, msg, d0, d1):
        w = self.win
        w["done"].append(d1)
        for p in msg.perfs:
            w[p.type].append(p.time_ms_duration)
        w["decode_spans"].append((d0, d1))
        w["bpu_spans"].append((meta["bpu0"], meta["bpu1"]))
        w["objects"].append(len(msg.targets))
        if self.counts0 is None:
            self.counts0 = meta["counts"]
        now = time.monotonic()
        if now - self.t_report < REPORT_S:
            return
        span = now - self.t_report
        received = meta["counts"][0] - self.counts0[0]
        skipped = meta["counts"][1] - self.counts0[1]
        dec, bpu = w["decode_spans"], w["bpu_spans"]
        dec_time = sum(b - a for a, b in dec)
        shared = overlap(dec, bpu) / dec_time if dec_time else 0.0
        mean = lambda k: np.mean(w[k]) if w[k] else float("nan")  # noqa: E731
        p95 = lambda k: np.percentile(w[k], 95) if w[k] else float("nan")  # noqa: E731
        self.log.info(
            "%.1f fps (frames in %.1f/s, skipped %d) | wait %.1f ms, bpu %.1f, copy %.1f, "
            "decode %.1f (p95 %.1f) | latency camera->detections %.1f ms (p95 %.1f) | "
            "BPU busy %.0f %%, decode busy %.0f %%, BPU busy during decode %.0f %% | %.1f objects" % (
                len(w["done"]) / span, received / span, skipped, mean("wait"), mean("bpu"),
                mean("copy"), mean("decode"), p95("decode"), mean("total"), p95("total"),
                sum(b - a for a, b in bpu) / span * 100, dec_time / span * 100, shared * 100,
                mean("objects")))
        self.win = collections.defaultdict(list)
        self.t_report, self.counts0 = now, meta["counts"]

    def close(self):
        if self.viewer:
            self.live.stop.set()
        self.slots = self.views = None
        for s in self.shms:
            try:
                s.close()
            except BufferError:
                pass
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def decode_worker(cfg, tasks, free):
    """Entry of the worker process."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)      # the parent decides when to stop
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    dec = Decoder(cfg, free)
    parent = os.getppid()
    try:
        while True:
            try:
                task = tasks.get(timeout=1.0)
            except queue.Empty:
                if os.getppid() != parent:         # parent gone
                    break
                continue
            if task is None:
                break
            dec.handle(*task)
    finally:
        dec.close()


# ---- BPU stage: this process --------------------------------------------------------

class Segmenter:
    def __init__(self, node, dnn, Image, qos):
        self.node, self.log = node, node.get_logger()
        for name, default in (("model", os.path.expanduser("~/models/sorter_v3.bin")),
                              ("classes", "sorter"), ("conf", 0.5), ("iou", 0.5),
                              ("image_topic", "/image_yolo"),
                              ("det_topic", "/perception/detections"),
                              ("camera_width", 1920), ("camera_height", 1080),
                              ("view_port", 8080), ("view_topic", "/sorter/view/compressed"),
                              ("view_hz", 5.0),
                              ("seg_dir", os.path.join(os.path.dirname(HERE), "scripts"))):
            node.declare_parameter(name, default)
        p = lambda n: node.get_parameter(n).value  # noqa: E731
        sys.path.insert(0, p("seg_dir"))
        import test_seg_offline as seg
        self.seg = seg
        seg.names = seg.CLASS_SETS.get(p("classes")) or tuple(p("classes").split(","))
        self.frame_bytes = seg.SIZE * seg.SIZE * 3 // 2

        self.model = dnn.load(p("model"))[0]
        blank = np.zeros(self.frame_bytes, np.uint8)
        blank[seg.SIZE * seg.SIZE:] = 128
        heads, proto = seg.split_outputs(self.model.forward(blank))
        layout, slot_bytes = slot_layout(raw_arrays(heads, proto), self.frame_bytes)
        self.shms = [shared_memory.SharedMemory(create=True, size=slot_bytes) for _ in range(SLOTS)]
        self.views = [slot_views(s.buf, layout) for s in self.shms]
        scales = {(s, r): sc for s in heads for r, (_, sc) in heads[s].items()}
        scales[PROTO] = proto[1]
        cfg = SimpleNamespace(
            seg_dir=p("seg_dir"), names=seg.names, conf=p("conf"), iou=p("iou"),
            geo=geometry(p("camera_width"), p("camera_height"), seg.SIZE), layout=layout,
            scales=scales, shm_names=[s.name for s in self.shms], det_topic=p("det_topic"),
            view_port=p("view_port"), view_topic=p("view_topic"), view_hz=p("view_hz"))
        ctx = mp.get_context("spawn")
        self.tasks, self.free = ctx.Queue(), ctx.Queue()
        for i in range(SLOTS):
            self.free.put(i)
        self.worker = ctx.Process(target=decode_worker, name="seg_decode", daemon=True,
                                  args=(cfg, self.tasks, self.free))
        self.worker.start()

        self.newest, self.cv = None, threading.Condition()
        self.stopping = threading.Event()
        self.received = self.skipped = 0
        node.create_subscription(Image, p("image_topic"), self.on_image, qos)
        self.thread = threading.Thread(target=self.bpu_loop, daemon=True)
        self.thread.start()
        self.log.info(
            "model %s (%d classes), %s -> %s, %d slots x %.1f MB, decode in process %d%s" % (
                os.path.basename(p("model")), len(seg.names), p("image_topic"), p("det_topic"),
                SLOTS, slot_bytes / 1e6, self.worker.pid,
                ", view on port %d" % p("view_port") if p("view_port") else ""))

    def on_image(self, msg):
        t, ros_ns = time.monotonic(), self.node.get_clock().now().nanoseconds
        with self.cv:
            if self.newest is not None:
                self.skipped += 1           # BPU still busy: the older frame is dropped
            self.newest = (msg, t, ros_ns)
            self.received += 1
            self.cv.notify()

    def bpu_loop(self):
        while not self.stopping.is_set():
            with self.cv:
                self.cv.wait_for(lambda: self.newest is not None or self.stopping.is_set(), 1.0)
                if self.newest is None:
                    continue
                (msg, t_recv, recv_ns), self.newest = self.newest, None
            try:
                frame = np.frombuffer(msg.data, np.uint8)
            except TypeError:
                frame = np.asarray(msg.data, np.uint8)
            if frame.size != self.frame_bytes:
                self.log.error("frame of %d bytes, expected %dx%d NV12" % (
                    frame.size, self.seg.SIZE, self.seg.SIZE), throttle_duration_sec=5.0)
                continue
            try:
                slot = self.free.get(timeout=1.0)
            except queue.Empty:
                self.skipped += 1           # CPU stage behind
                continue
            t0 = time.monotonic()
            heads, proto = self.seg.split_outputs(self.model.forward(frame))
            t1 = time.monotonic()
            view = self.views[slot]
            for k, a in raw_arrays(heads, proto).items():
                np.copyto(view[k], a)
            np.copyto(view[FRAME], frame)
            t2 = time.monotonic()
            st = msg.header.stamp
            self.tasks.put((slot, {"stamp_ns": st.sec * 10**9 + st.nanosec, "recv": t_recv,
                                   "recv_ns": recv_ns, "bpu0": t0, "bpu1": t1, "copy1": t2,
                                   "counts": (self.received, self.skipped)}))

    def close(self):
        self.stopping.set()
        with self.cv:
            self.cv.notify_all()
        self.thread.join(timeout=2.0)
        self.tasks.put(None)
        self.worker.join(timeout=5.0)
        if self.worker.is_alive():
            self.worker.terminate()
            self.worker.join(timeout=2.0)
        self.views = None
        for s in self.shms:
            try:
                s.close()
            except BufferError:
                pass
            s.unlink()


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from hobot_dnn import pyeasy_dnn as dnn
    from sensor_msgs.msg import Image
    rclpy.init()
    # own handlers: a node started in the background (nohup ... &) inherits
    # SIGINT as ignored; spin_once with a timeout lets them run even when no
    # frames arrive (camera already stopped)
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = Node("segmenter")
    seg = None
    try:
        seg = Segmenter(node, dnn, Image,
                        QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # finish the clean-up
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if seg is not None:
            seg.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
