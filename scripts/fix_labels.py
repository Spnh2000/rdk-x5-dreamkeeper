#!/usr/bin/env python3
"""Apply manual corrections and clean-up rules to drafted labels (laptop).

Input: draft labels from autolabel.py (YOLO segmentation .txt per image) and
a JSON file with corrections by object number (the numbers in the review
overlays):
    {"p1_004": {"set": {"2": "rpi_case"}, "drop": [5],
                "add": [[x0, y0, x1, y1, "rpi_case"]]}}       (full-image pixels)
"add" boxes are turned into masks with SAM 2.

Then, for every image, these rules remove what is not a sorting object:
  - objects mostly outside the work area of the pose (table frame, corners);
  - objects lying mostly inside another one (strips, duplicates);
  - small dark pieces (mug handles).
Writes <out>/labels/*.txt and numbered review sheets <out>/review/*.jpg.

    <venv>/bin/python fix_labels.py --images <dataset> --draft <draft labels> \
        --fixes fixes.json --out <final labels>
"""
import argparse
import glob
import json
import os

import cv2
import numpy as np

CLASSES = ["cup", "banana", "rpi_case", "rdkx5_case", "ruler"]
COLOURS = [(255, 80, 80), (0, 220, 255), (60, 200, 60), (200, 60, 200), (0, 140, 255)]
ON_PAPER = 0.5        # share of an object that must lie on the paper
INSIDE = 0.6          # an object this much inside a larger one is dropped
DARK_MIN_AREA = 8000  # px; smaller dark objects are handles or shadows


# Work area (the white paper) per arm pose, as a polygon in 640x360 preview
# coordinates (x3 for the full image). The camera does not move within a
# pose, so one outline per pose is enough. Pose 1 sees only paper.
WORK_AREA = {
    "p1": None,
    "p2": [(0, 0), (590, 0), (600, 360), (0, 360)],
    "p3": [(10, 15), (555, 10), (555, 300), (10, 285)],
    "p4": [(40, 12), (560, 8), (610, 360), (0, 360), (0, 40)],
}
WORK_AREA["d2"] = WORK_AREA["p2"]   # distractor round, same arm pose as p2
WORK_AREA["t2"] = None               # bare table (no paper), pose 2: whole image


def paper_region(name, shape):
    poly = WORK_AREA.get(name.split("_")[0])
    if poly is None:
        return np.ones(shape[:2], bool)
    region = np.zeros(shape[:2], np.uint8)
    cv2.fillPoly(region, [np.array(poly, np.int32) * 3], 1)
    return region.astype(bool)


def to_mask(poly, w, h):
    m = np.zeros((h, w), np.uint8)
    cv2.fillPoly(m, [poly.astype(np.int32)], 1)
    return m.astype(bool)


def polygon(mask):
    cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    c = cv2.approxPolyDP(c, 0.002 * cv2.arcLength(c, True), True)
    return c.reshape(-1, 2).astype(float) if len(c) >= 3 else None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--images", required=True)
    ap.add_argument("--draft", required=True, help="folder with the draft .txt labels")
    ap.add_argument("--fixes", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--sam", default="sam2.1_b.pt")
    args = ap.parse_args()
    fixes = json.load(open(args.fixes))
    sam = None
    os.makedirs(os.path.join(args.out, "labels"), exist_ok=True)
    os.makedirs(os.path.join(args.out, "review"), exist_ok=True)
    counts, tiles = [0] * len(CLASSES), []
    for path in sorted(glob.glob(os.path.join(args.images, "*.jpg"))):
        name = os.path.basename(path)[:-4]
        img = cv2.imread(path)
        h, w = img.shape[:2]
        objs = []                                   # [class id, polygon px, source]
        for line in open(os.path.join(args.draft, name + ".txt")).read().splitlines():
            v = line.split()
            if v:
                objs.append([int(v[0]), np.array(v[1:], float).reshape(-1, 2) * [w, h], "auto"])
        fx = fixes.get(name, {})
        for i, c in fx.get("set", {}).items():
            objs[int(i)][0], objs[int(i)][2] = CLASSES.index(c), "set"
        for i in sorted(fx.get("drop", []), reverse=True):
            objs.pop(int(i))
        if fx.get("add"):
            if sam is None:
                from ultralytics import SAM
                sam = SAM(args.sam)
            res = sam(path, bboxes=[a[:4] for a in fx["add"]], verbose=False)[0]
            for m, a in zip(res.masks.data.cpu().numpy() > 0.5, fx["add"]):
                p = polygon(m)
                if p is not None:
                    objs.append([CLASSES.index(a[4]), p, "added"])

        paper = paper_region(name, img.shape)
        grey = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        masks = [to_mask(p, w, h) for _, p, _ in objs]
        keep = []
        for i in sorted(range(len(objs)), key=lambda i: -masks[i].sum()):
            m, cls, src = masks[i], objs[i][0], objs[i][2]
            if src == "auto":
                if (m & paper).sum() < ON_PAPER * m.sum():
                    continue
                if any((m & masks[k]).sum() > INSIDE * m.sum() for k in keep):
                    continue
                if np.median(grey[m]) < 90 and m.sum() < DARK_MIN_AREA:
                    continue
            keep.append(i)
        keep.sort()

        lines, view = [], img.copy()
        for n, i in enumerate(keep):
            cls, p, _ = objs[i]
            counts[cls] += 1
            lines.append(f"{cls} " + " ".join(f"{x / w:.5f} {y / h:.5f}" for x, y in p))
            pi = p.astype(np.int32)
            cv2.polylines(view, [pi], True, COLOURS[cls], 8)
            x, y = pi.mean(axis=0).astype(int)
            tag = f"{n}{'CBPRL'[cls]}"
            cv2.putText(view, tag, (x - 40, y + 20), 0, 2.6, (0, 0, 0), 14)
            cv2.putText(view, tag, (x - 40, y + 20), 0, 2.6, COLOURS[cls], 6)
        with open(os.path.join(args.out, "labels", name + ".txt"), "w") as f:
            f.write("\n".join(lines) + ("\n" if lines else ""))
        t = cv2.resize(view, (640, 360))
        cv2.putText(t, name, (5, 30), 0, 1.0, (0, 0, 255), 3)
        tiles.append(t)
    while len(tiles) % 9:
        tiles.append(np.zeros_like(tiles[0]))
    for k in range(0, len(tiles), 9):
        t = tiles[k:k + 9]
        cv2.imwrite(os.path.join(args.out, "review", f"sheet{k // 9:02d}.jpg"),
                    np.vstack([np.hstack(t[i:i + 3]) for i in (0, 3, 6)]),
                    [cv2.IMWRITE_JPEG_QUALITY, 80])
    print("objects per class:", dict(zip(CLASSES, counts)))


if __name__ == "__main__":
    main()
