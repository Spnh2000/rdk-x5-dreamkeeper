#!/usr/bin/env python3
"""Run YOLOv8n-seg on the BPU over recorded NV12 frames (offline replay).

For every <name>.nv12 (+ <name>.json with width/height) in --data, or every
<name>.jpg if there are no .nv12 files (converted to NV12 first), it
letterboxes the frame to 640x640 exactly like imx708_cam_node, runs the model
with the RDK's Python BPU API (hobot_dnn), decodes boxes and masks on the CPU
and prints per object: class, confidence, box, mask area, and the grasp angle
and width from the mask's minimum-area rectangle. With --overlay it also
writes <out>/<name>_seg.jpg with the masks drawn. A summary with BPU and
post-processing times closes the run.

Run on the RDK X5 (the letterbox class imports rclpy):
    source /opt/tros/humble/setup.bash
    python3 test_seg_offline.py --data ~/survey --overlay
    python3 test_seg_offline.py --data ~/dataset --model ~/models/sorter_v1.bin \
        --classes sorter --overlay
"""
import argparse
import glob
import json
import os
import sys
import time

import cv2
import numpy as np

MODEL = "/opt/hobot/model/x5/basic/yolov8_seg_640x640_nv12.bin"
SIZE = 640
STRIDES = (8, 16, 32)
REG, NUM_MASK = 16, 32

COCO = ("person bicycle car motorcycle airplane bus train truck boat traffic_light "
        "fire_hydrant stop_sign parking_meter bench bird cat dog horse sheep cow "
        "elephant bear zebra giraffe backpack umbrella handbag tie suitcase frisbee "
        "skis snowboard sports_ball kite baseball_bat baseball_glove skateboard "
        "surfboard tennis_racket bottle wine_glass cup fork knife spoon bowl banana "
        "apple sandwich orange broccoli carrot hot_dog pizza donut cake chair couch "
        "potted_plant bed dining_table toilet tv laptop mouse remote keyboard "
        "cell_phone microwave oven toaster sink refrigerator book clock vase "
        "scissors teddy_bear hair_drier toothbrush").split()
SORTER = ("cup", "banana", "rpi_case", "rdkx5_case", "ruler")   # train_seg.py
CLASS_SETS = {"coco": COCO, "sorter": SORTER}
names = COCO
COLOURS = [(255, 80, 80), (0, 220, 255), (60, 200, 60), (200, 60, 200), (0, 140, 255),
           (255, 200, 0), (120, 120, 255), (0, 255, 140)]


def raw_nhwc(out):
    """Raw output with channels last and the batch removed (a view, no copy),
    and its dequantisation scales (per channel, or one value; None if the
    output is already float)."""
    a = out.buffer
    # The layout label is not reliable: the 160x160 prototype output reports
    # NCHW but is stored as (1, 160, 160, 32). Channels-first only if the last
    # two axes are the (square) spatial ones.
    if a.ndim == 4 and a.shape[2] == a.shape[3] and a.shape[1] != a.shape[2]:
        a = a.transpose(0, 2, 3, 1)
    scale = None
    if a.dtype != np.float32:
        scale = np.asarray(getattr(out.properties, "scale_data", []), np.float32)
        if not scale.size:
            scale = np.ones(1, np.float32)
    return a[0], scale


def dequant(raw, scale):
    v = raw.astype(np.float32)
    return v if scale is None else v * scale


def split_outputs(outputs):
    """Sort the 10 outputs by role from their shapes: per stride cls / box /
    mask coefficients, plus the 160x160 prototype masks. Each entry is
    (raw array, scales); nothing is dequantised here. The class output may be
    wider than the class list (pad_cls_onnx.py pads it to a multiple of 8 for
    the BPU); the extra channels are dummies that decode() never selects."""
    heads = {s: {} for s in STRIDES}
    proto = None
    for o in outputs:
        a, scale = raw_nhwc(o)
        h, w, c = a.shape
        if h == SIZE // 4 and c == NUM_MASK:
            proto = (a, scale)
            continue
        role = {4 * REG: "box", NUM_MASK: "coef"}.get(c, "cls")   # any other width: classes
        if role == "cls" and (c < len(names) or c - len(names) >= 8):
            sys.exit(f"model has {c} class channels, --classes gives {len(names)}")
        heads[SIZE // h][role] = (a, scale)
    return heads, proto


def class_hits(cls, scale, logit_thr):
    """Cells (ys, xs) where any real class is above the threshold. Integer
    outputs are compared raw: v * scale > thr  <=>  v > floor(thr / scale)."""
    n, c = len(names), cls.shape[-1]
    if scale is None:
        thr = np.full(c, np.inf, np.float32)
        thr[:n] = logit_thr
    else:
        thr = np.full(c, np.iinfo(cls.dtype).max, cls.dtype)
        thr[:n] = np.floor(logit_thr / scale[:n])
    above = cls > thr
    if above.flags.c_contiguous and c % 8 == 0:
        # numpy's any() over a short last axis is slow on the A55 cores; read
        # each group of 8 bools as one 64-bit word instead
        words = above.view(np.uint64)
        hit = words[..., 0] != 0 if words.shape[-1] == 1 else words.any(axis=-1)
    else:
        hit = above.any(axis=-1)
    return np.nonzero(hit)


def decode(heads, proto, conf, iou, roi=None):
    """Detections above conf after per-class NMS, with masks.

    Speed (CPU of the RDK X5): only the class scores are read for every cell,
    compared as raw integers against a per-channel threshold; boxes and mask
    coefficients are dequantised for the candidate cells only, all strides in
    one go. A mask is computed only inside its box: the 160x160 prototypes
    are cropped to the box (plus one cell), multiplied with the coefficients,
    scaled up x4 and cut at logit 0 (as Ultralytics does; no sigmoid).
    roi=(x0, y0, x1, y1) limits masks to the image part of the letterboxed
    input. Each detection: cls, conf, box (input pixels), mask (uint8, box
    sized) and mask_xy (top-left corner of the mask in input pixels)."""
    n = len(names)
    logit_thr = -np.log(1 / conf - 1)
    logits, regs, coefs, centres, strides = [], [], [], [], []
    for s in STRIDES:
        cls, cs = heads[s]["cls"]
        ys, xs = class_hits(cls, cs, logit_thr)
        if not len(ys):
            continue
        logits.append(dequant(cls[ys, xs, :n], None if cs is None else cs[:n]))
        braw, bs = heads[s]["box"]
        regs.append(dequant(braw[ys, xs], bs))
        craw, ccs = heads[s]["coef"]
        coefs.append(dequant(craw[ys, xs], ccs))
        centres.append(np.stack([xs + 0.5, ys + 0.5], axis=1) * s)
        strides.append(np.full(len(ys), s, np.float32))
    if not logits:
        return []
    logits, coefs = np.concatenate(logits), np.concatenate(coefs)
    centres, strides = np.concatenate(centres), np.concatenate(strides)
    classes = logits.argmax(axis=1)
    scores = 1 / (1 + np.exp(-logits[np.arange(len(classes)), classes]))
    reg = np.concatenate(regs).reshape(-1, 4, REG)          # DFL: expected distance
    reg = np.exp(reg - reg.max(axis=2, keepdims=True))
    dist = (reg @ np.arange(REG, dtype=np.float32)) / reg.sum(axis=2) * strides[:, None]
    boxes = np.concatenate([centres - dist[:, :2], centres + dist[:, 2:]], axis=1)
    xywh = np.concatenate([boxes[:, :2], boxes[:, 2:] - boxes[:, :2]], axis=1)
    keep = np.asarray(cv2.dnn.NMSBoxesBatched(xywh.astype(np.float64), scores.astype(np.float64),
                                              classes.astype(np.int32), conf, iou)).reshape(-1)
    praw, pscale = proto
    ph, pw, _ = praw.shape
    k = SIZE // pw
    rx0, ry0, rx1, ry1 = roi or (0, 0, SIZE, SIZE)
    dets = []
    for i in keep:
        b = np.clip(boxes[i], 0, SIZE).astype(int)
        x0, y0, x1, y1 = max(b[0], rx0), max(b[1], ry0), min(b[2], rx1), min(b[3], ry1)
        if x1 <= x0 or y1 <= y0:
            continue
        px0, py0 = max(x0 // k - 1, 0), max(y0 // k - 1, 0)
        px1, py1 = min(-(-x1 // k) + 1, pw), min(-(-y1 // k) + 1, ph)
        coef = coefs[i] if pscale is None else coefs[i] * pscale
        logit = praw[py0:py1, px0:px1].astype(np.float32) @ coef
        up = cv2.resize(logit, ((px1 - px0) * k, (py1 - py0) * k),
                        interpolation=cv2.INTER_LINEAR)
        ox, oy = px0 * k, py0 * k
        dets.append({"cls": names[classes[i]], "conf": float(scores[i]),
                     "box": boxes[i].tolist(), "mask_xy": (int(x0), int(y0)),
                     "mask": (up[y0 - oy:y1 - oy, x0 - ox:x1 - ox] > 0).view(np.uint8)})
    return sorted(dets, key=lambda d: -d["conf"])


def grasp_info(d, left, top, scale):
    """Largest outline of a detection's mask in original image pixels (the
    letterbox offset left/top removed, divided by the letterbox scale), its
    minimum-area rectangle, and the grasp angle across the short side."""
    x, y = d["mask_xy"]
    cnts, _ = cv2.findContours(d["mask"], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE,
                               offset=(x - left, y - top))
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea).astype(np.float32) / scale
    rect = cv2.minAreaRect(c)
    (cx, cy), (rw, rh), ang = rect
    return {"contour": c, "rect": rect, "centre": (cx, cy), "area": cv2.contourArea(c),
            "length": max(rw, rh), "width": min(rw, rh),
            "angle": ang + 90 if rw > rh else ang}


def bgr_to_nv12(bgr):
    h, w = bgr.shape[:2]
    i420 = cv2.cvtColor(bgr, cv2.COLOR_BGR2YUV_I420).reshape(-1)
    y, u, v = i420[:w * h], i420[w * h:w * h * 5 // 4], i420[w * h * 5 // 4:]
    return np.concatenate([y, np.stack([u, v], axis=1).reshape(-1)])


def load_frames(data):
    """(name, nv12 bytes, width, height) for the .nv12 files, else the .jpg files."""
    paths = sorted(glob.glob(os.path.join(data, "*.nv12")))
    if paths:
        for path in paths:
            meta = json.load(open(os.path.splitext(path)[0] + ".json"))
            yield (os.path.splitext(os.path.basename(path))[0], np.fromfile(path, np.uint8),
                   meta["width"], meta["height"])
        return
    for path in sorted(glob.glob(os.path.join(data, "*.jpg"))):
        bgr = cv2.imread(path)
        yield (os.path.splitext(os.path.basename(path))[0], bgr_to_nv12(bgr),
               bgr.shape[1], bgr.shape[0])


def main():
    global names
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--data", default=os.path.expanduser("~/survey"))
    ap.add_argument("--out", default=None, help="overlay folder (default <data>/seg)")
    ap.add_argument("--node", default=os.path.expanduser("~/imx708_ros"))
    ap.add_argument("--model", default=MODEL)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--iou", type=float, default=0.5)
    ap.add_argument("--classes", default="coco",
                    help="class names: coco, sorter, or a comma-separated list")
    ap.add_argument("--overlay", action="store_true")
    args = ap.parse_args()
    names = CLASS_SETS.get(args.classes) or tuple(args.classes.split(","))
    sys.path.insert(0, args.node)
    from imx708_cam_node import Nv12Letterbox  # noqa: E402
    from hobot_dnn import pyeasy_dnn as dnn  # noqa: E402

    model = dnn.load(args.model)[0]
    out_dir = args.out or os.path.join(args.data, "seg")
    if args.overlay:
        os.makedirs(out_dir, exist_ok=True)
    t_bpu, t_post, n_img, per_class = [], [], 0, {}
    for name, frame, w, h in load_frames(args.data):
        lb = Nv12Letterbox(w, h, SIZE)
        inp = lb(frame).copy()
        t0 = time.perf_counter()
        outputs = model.forward(inp)
        t1 = time.perf_counter()
        heads, proto = split_outputs(outputs)
        dets = decode(heads, proto, args.conf, args.iou,
                      roi=(lb.left, lb.top, lb.left + lb.nw, lb.top + lb.nh))
        scale = lb.nw / w
        objs = [(d, g) for d in dets
                if (g := grasp_info(d, lb.left, lb.top, scale)) is not None]
        t2 = time.perf_counter()
        if n_img:  # first run includes warm-up
            t_bpu.append(t1 - t0)
            t_post.append(t2 - t1)
        n_img += 1
        print(f"\n{name}: {len(objs)} objects (BPU {1000*(t1-t0):.1f} ms, "
              f"decode {1000*(t2-t1):.1f} ms)")
        rgb = None
        if args.overlay:
            y = frame[:w * h * 3 // 2].reshape(h * 3 // 2, w)
            rgb = cv2.cvtColor(y, cv2.COLOR_YUV2BGR_NV12)
        for d, g in objs:
            per_class[d["cls"]] = per_class.get(d["cls"], 0) + 1
            (cx, cy) = g["centre"]
            print(f"  {d['cls']:12s} {d['conf']:.2f}  centre ({cx:6.0f},{cy:6.0f}) px  "
                  f"mask {g['area']:8.0f} px2  length {g['length']:5.0f} px  "
                  f"width {g['width']:5.0f} px  grasp angle {g['angle']:6.1f} deg")
            if rgb is not None:
                colour = COLOURS[names.index(d["cls"]) % len(COLOURS)]
                cv2.drawContours(rgb, [g["contour"].astype(np.int32)], -1, colour, 3)
                cv2.polylines(rgb, [cv2.boxPoints(g["rect"]).astype(np.int32)], True, colour, 1)
                cv2.putText(rgb, f"{d['cls']} {d['conf']:.2f}", (int(cx), int(cy)),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, colour, 2)
        if rgb is not None:
            cv2.imwrite(os.path.join(out_dir, name + "_seg.jpg"), rgb,
                        [cv2.IMWRITE_JPEG_QUALITY, 90])
    if t_bpu:
        print(f"\n{n_img} images. BPU forward (Python API) mean "
              f"{1000*np.mean(t_bpu):.1f} ms, decode + masks + outlines on CPU mean "
              f"{1000*np.mean(t_post):.1f} ms")
    print("objects per class:", per_class)


if __name__ == "__main__":
    main()
