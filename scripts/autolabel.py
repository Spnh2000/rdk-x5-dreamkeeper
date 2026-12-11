#!/usr/bin/env python3
"""Draft segmentation labels for the sorter dataset (runs on the laptop).

For every image in --images:
  1. candidate boxes come from two models: YOLO-World (open vocabulary, text
     prompts) and FastSAM ("segment everything", finds objects YOLO-World
     misses, e.g. the ruler and the black case); boxes covering much of the
     image are dropped;
  2. SAM 2 turns every box into a clean mask; duplicates and pieces lying
     inside a larger object (mug inside, handle) are dropped, and so are plain
     paper pieces (light, no print, at the border), table edges, masks that
     merge two objects, and small fragments at the border;
  3. the class comes from the mask itself (YOLO-World's names are unreliable
     from above), see classify();
  4. corrections from --fixes are applied (by object number in the overlay);
  5. writes <out>/labels/<name>.txt in YOLO segmentation format and
     <out>/review/<name>.jpg with numbered outlines, for checking by eye.

The labels are drafts: review every image and correct them before training.

    <venv>/bin/python autolabel.py --images <dataset dir> --out <label dir> [--fixes fixes.json]

fixes.json: {"p1_002": {"set": {"3": "rdkx5_case"}, "drop": [5],
                        "add": [[x0, y0, x1, y1, "ruler"]]}}   (pixels of the full image)
"""
import argparse
import glob
import json
import os

import cv2
import numpy as np

CLASSES = ["cup", "banana", "rpi_case", "rdkx5_case", "ruler"]
PROMPTS = {  # text prompt -> minimum score
    "mug": 0.12, "cup": 0.12, "banana": 0.20,
    "small white box": 0.06, "white box": 0.06, "box": 0.06,
    "black box": 0.06, "black rectangular box": 0.06,
    "folding ruler": 0.06, "ruler": 0.06, "stick": 0.06,
}
MAX_AREA = 0.15        # share of the image; larger boxes/masks are table or paper
MIN_AREA = 3000        # px
EDGE_MIN_AREA = 15000  # px; smaller masks touching the border are skipped
CUP_MIN_AREA = 15000   # px; smaller dark round pieces are handles
DUP_IOU = 0.5          # masks overlapping more than this are the same object
INSIDE = 0.8           # a mask this much inside a kept one is a part of it
COLOURS = [(255, 80, 80), (0, 220, 255), (60, 200, 60), (200, 60, 200), (0, 140, 255)]


def world_boxes(world, path, prompts, imgsz, w, h):
    r = world.predict(path, conf=0.06, imgsz=imgsz, verbose=False)[0]
    out = []
    for c, s, b in zip(r.boxes.cls.tolist(), r.boxes.conf.tolist(), r.boxes.xyxy.tolist()):
        if s >= PROMPTS[prompts[int(c)]] and (b[2] - b[0]) * (b[3] - b[1]) <= MAX_AREA * w * h:
            out.append(b)
    return out


def fastsam_boxes(fsam, path, w, h):
    r = fsam(path, imgsz=1024, conf=0.3, iou=0.7, retina_masks=True, verbose=False)[0]
    out = []
    if r.masks is None:
        return out
    for m in r.masks.data.cpu().numpy() > 0.5:
        a = m.sum()
        if MIN_AREA <= a <= MAX_AREA * w * h:
            ys, xs = np.nonzero(m)
            out.append([float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max())])
    return out


def shape(mask):
    cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    c = max(cnts, key=cv2.contourArea)
    (_, _), (rw, rh), _ = cv2.minAreaRect(c)
    return cv2.contourArea(c) / max(rw * rh, 1), max(rw, rh) / max(min(rw, rh), 1)


def classify(mask, hsv, grey, at_edge):
    """(class id, or None for paper / table / unclear, short reason)."""
    px = hsv[mask]
    yellow = np.mean((px[:, 0] > 15) & (px[:, 0] < 40) & (px[:, 1] > 90) & (px[:, 2] > 110))
    if yellow > 0.4:
        return 1, f"y{yellow:.2f}"
    fill, aspect = shape(mask)
    if np.median(px[:, 2]) < 90:                      # dark: mug or black case
        info = f"f{fill:.2f} a{aspect:.1f}"
        if fill < 0.6 or (at_edge and fill < 0.75):
            return None, info                          # table edge, shadow
        if aspect > 2.2 or (fill > 0.9 and aspect > 1.5 and not at_edge):
            return 3, info
        if mask.sum() < CUP_MIN_AREA:
            return None, info                          # loose handle or rim piece
        return 0, info
    inner = cv2.erode(mask.astype(np.uint8), np.ones((9, 9), np.uint8)).astype(bool)
    if inner.sum() < 200:
        return None, "thin"
    v = grey[inner].astype(np.int16)
    ink = np.mean(np.abs(v - np.median(v)) > 35)       # share of printed pixels
    info = f"f{fill:.2f} a{aspect:.1f} i{ink:.3f}"
    if at_edge and ink < 0.01:
        return None, info                              # paper piece at the border
    if aspect > 5.5 and fill > 0.7:
        return 4, info                                 # folded ruler: long bar
    if ink >= 0.04 and fill > 0.8:
        return 2, info                                 # printed box
    return None, info


def is_union(m, masks):
    """True if m covers two or more separate candidate objects (merged mask)."""
    parts = [k for k in masks if k is not m and k.sum() >= 0.25 * m.sum()
             and (m & k).sum() / k.sum() > INSIDE]
    for i, a in enumerate(parts):
        for b in parts[i + 1:]:
            if (a & b).sum() / (a | b).sum() < 0.3:
                return True
    return False


def polygon(mask):
    cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    c = cv2.approxPolyDP(c, 0.002 * cv2.arcLength(c, True), True)
    return c.reshape(-1, 2) if len(c) >= 3 else None


def sam_masks(sam, path, boxes):
    if not boxes:
        return []
    res = sam(path, bboxes=boxes, verbose=False)[0]
    return list(res.masks.data.cpu().numpy() > 0.5) if res.masks is not None else []


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--images", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--fixes", help="JSON file with manual corrections")
    ap.add_argument("--world", default="yolov8l-worldv2.pt")
    ap.add_argument("--fastsam", default="FastSAM-x.pt")
    ap.add_argument("--sam", default="sam2.1_b.pt")
    ap.add_argument("--imgsz", type=int, default=960)
    ap.add_argument("--only", nargs="*", help="image names to (re)label")
    args = ap.parse_args()
    from ultralytics import SAM, FastSAM, YOLOWorld

    fixes = json.load(open(args.fixes)) if args.fixes else {}
    prompts = list(PROMPTS)
    world = YOLOWorld(args.world)
    world.set_classes(prompts)
    fsam, sam = FastSAM(args.fastsam), SAM(args.sam)
    os.makedirs(os.path.join(args.out, "labels"), exist_ok=True)
    os.makedirs(os.path.join(args.out, "review"), exist_ok=True)
    paths = sorted(glob.glob(os.path.join(args.images, "*.jpg")))
    if args.only:
        paths = [p for p in paths if os.path.basename(p)[:-4] in args.only]
    for path in paths:
        name = os.path.basename(path)[:-4]
        img = cv2.imread(path)
        h, w = img.shape[:2]
        hsv, grey = cv2.cvtColor(img, cv2.COLOR_BGR2HSV), cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        boxes = world_boxes(world, path, prompts, args.imgsz, w, h) + fastsam_boxes(fsam, path, w, h)
        masks = [m for m in sam_masks(sam, path, boxes) if MIN_AREA <= m.sum() <= MAX_AREA * w * h]
        objects = []                                     # [mask, class id, info]
        for m in sorted(masks, key=lambda m: -m.sum()):  # large first: parts come later
            if is_union(m, masks) or any((m & k).sum() / ((m | k).sum()) > DUP_IOU
                   or (m & k).sum() / m.sum() > INSIDE for k, _, _ in objects):
                continue
            ys, xs = np.nonzero(m)
            at_edge = xs.min() < 4 or ys.min() < 4 or xs.max() > w - 5 or ys.max() > h - 5
            if at_edge and m.sum() < EDGE_MIN_AREA:
                continue
            cls, info = classify(m, hsv, grey, at_edge)
            if cls is not None:
                objects.append([m, cls, info])
        fx = fixes.get(name, {})
        for i, c in fx.get("set", {}).items():
            objects[int(i)][1:] = [CLASSES.index(c), "fixed"]
        for i in sorted(fx.get("drop", []), reverse=True):
            objects.pop(int(i))
        added = fx.get("add", [])
        for m, a in zip(sam_masks(sam, path, [a[:4] for a in added]), added):
            objects.append([m, CLASSES.index(a[4]), "added"])

        lines, view = [], img.copy()
        for i, (m, cls, info) in enumerate(objects):
            poly = polygon(m)
            if poly is None:
                continue
            lines.append(f"{cls} " + " ".join(f"{x / w:.5f} {y / h:.5f}" for x, y in poly))
            cv2.polylines(view, [poly.astype(np.int32)], True, COLOURS[cls], 4)
            x, y = poly.min(axis=0)
            cv2.putText(view, f"{i} {CLASSES[cls]} {info}", (int(x), int(y) + 32),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.1, COLOURS[cls], 3)
        with open(os.path.join(args.out, "labels", name + ".txt"), "w") as f:
            f.write("\n".join(lines) + ("\n" if lines else ""))
        cv2.putText(view, name, (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 0, 255), 3)
        cv2.imwrite(os.path.join(args.out, "review", name + ".jpg"), view,
                    [cv2.IMWRITE_JPEG_QUALITY, 85])
        print(f"{name}: " + ", ".join(f"{i} {CLASSES[o[1]]}" for i, o in enumerate(objects)),
              flush=True)


if __name__ == "__main__":
    main()
