#!/usr/bin/env python3
"""Draft labels with an already trained YOLOv8-seg model (laptop).

For new photos of the same objects the trained model is a much better
pre-labeller than autolabel.py: it writes one YOLO segmentation .txt per
image and a numbered review picture. Review every picture; wrong objects
(for example distractors the model takes for a sorting object) are dropped
or corrected with fix_labels.py and a fixes.json, by object number.

    <venv>/bin/python prelabel.py --model best.pt --images <dir> --out <draft dir> \
        [--only d2_001 d2_002] [--conf 0.25]
Writes <out>/labels/<name>.txt and <out>/review/<name>.jpg.
"""
import argparse
import glob
import os

import cv2
import numpy as np

COLOURS = [(255, 80, 80), (0, 220, 255), (60, 200, 60), (200, 60, 200), (0, 140, 255)]


def polygon(mask):
    cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    c = cv2.approxPolyDP(c, 0.002 * cv2.arcLength(c, True), True)
    return c.reshape(-1, 2) if len(c) >= 3 else None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--model", required=True)
    ap.add_argument("--images", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--only", nargs="*", help="image names to (re)label")
    args = ap.parse_args()
    from ultralytics import YOLO
    model = YOLO(args.model)
    names = model.names
    os.makedirs(os.path.join(args.out, "labels"), exist_ok=True)
    os.makedirs(os.path.join(args.out, "review"), exist_ok=True)
    paths = sorted(glob.glob(os.path.join(args.images, "*.jpg")))
    if args.only:
        paths = [p for p in paths if os.path.basename(p)[:-4] in args.only]
    for path in paths:
        name = os.path.basename(path)[:-4]
        r = model.predict(path, conf=args.conf, imgsz=640, retina_masks=True, verbose=False)[0]
        img = r.orig_img.copy()
        h, w = img.shape[:2]
        lines = []
        if r.masks is not None:
            for m, c, s in zip(r.masks.data.cpu().numpy() > 0.5, r.boxes.cls.tolist(),
                               r.boxes.conf.tolist()):
                poly = polygon(m)
                if poly is None:
                    continue
                i, c = len(lines), int(c)
                lines.append(f"{c} " + " ".join(f"{x / w:.5f} {y / h:.5f}" for x, y in poly))
                cv2.polylines(img, [poly.astype(np.int32)], True, COLOURS[c % len(COLOURS)], 4)
                x, y = poly.mean(axis=0).astype(int)
                tag = f"{i} {names[c]} {s:.2f}"
                cv2.putText(img, tag, (x - 80, y), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (0, 0, 0), 8)
                cv2.putText(img, tag, (x - 80, y), cv2.FONT_HERSHEY_SIMPLEX, 1.3,
                            COLOURS[c % len(COLOURS)], 3)
        with open(os.path.join(args.out, "labels", name + ".txt"), "w") as f:
            f.write("\n".join(lines) + ("\n" if lines else ""))
        cv2.putText(img, name, (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (0, 0, 255), 4)
        cv2.imwrite(os.path.join(args.out, "review", name + ".jpg"), img,
                    [cv2.IMWRITE_JPEG_QUALITY, 85])
        print(f"{name}: " + ", ".join(f"{i} {names[int(l.split()[0])]}"
                                      for i, l in enumerate(lines)), flush=True)


if __name__ == "__main__":
    main()
