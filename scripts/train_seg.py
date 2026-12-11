#!/usr/bin/env python3
"""Build the YOLO dataset from the labelled photos and fine-tune YOLOv8n-seg.

1. Splits the images into train / val (every --val-every-th image of each arm
   pose goes to val, so all poses are in both sets) and writes
   <work>/data.yaml with links to the images and labels.
2. Trains yolov8n-seg (COCO weights as the start) with augmentation suited to
   a top-down camera: flips both ways, rotations, colour shifts (the camera's
   white balance drifts).

Runs on the laptop's CPU:
    <venv>/bin/python train_seg.py --images <dataset> --labels <labels_final/labels> \
        --work <yolo dir> [--epochs 100]
"""
import argparse
import glob
import os
from collections import defaultdict

CLASSES = ["cup", "banana", "rpi_case", "rdkx5_case", "ruler"]


def build(images, labels, work, val_every):
    by_pose = defaultdict(list)
    for p in sorted(glob.glob(os.path.join(images, "*.jpg"))):
        by_pose[os.path.basename(p).split("_")[0]].append(p)
    split = {"train": [], "val": []}
    for paths in by_pose.values():
        for i, p in enumerate(paths):
            split["val" if i % val_every == val_every // 2 else "train"].append(p)
    for part, paths in split.items():
        for kind in ("images", "labels"):
            d = os.path.join(work, kind, part)
            os.makedirs(d, exist_ok=True)
            for f in os.listdir(d):
                os.remove(os.path.join(d, f))
        for p in paths:
            name = os.path.basename(p)[:-4]
            os.symlink(os.path.abspath(p), os.path.join(work, "images", part, name + ".jpg"))
            os.symlink(os.path.abspath(os.path.join(labels, name + ".txt")),
                       os.path.join(work, "labels", part, name + ".txt"))
    yaml = os.path.join(work, "data.yaml")
    with open(yaml, "w") as f:
        f.write(f"path: {os.path.abspath(work)}\ntrain: images/train\nval: images/val\nnames:\n")
        f.writelines(f"  {i}: {c}\n" for i, c in enumerate(CLASSES))
    print(f"train {len(split['train'])} images, val {len(split['val'])} images -> {yaml}")
    return yaml


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--images", required=True)
    ap.add_argument("--labels", required=True)
    ap.add_argument("--work", required=True)
    ap.add_argument("--model", default="yolov8n-seg.pt")
    ap.add_argument("--epochs", type=int, default=100)
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--val-every", type=int, default=7)
    ap.add_argument("--name", default="sorter_v1")
    args = ap.parse_args()
    yaml = build(args.images, args.labels, args.work, args.val_every)

    from ultralytics import YOLO
    YOLO(args.model).train(
        data=yaml, epochs=args.epochs, imgsz=640, batch=args.batch, device="cpu",
        workers=4, patience=30, project=os.path.join(args.work, "runs"), name=args.name,
        exist_ok=True, plots=True,
        fliplr=0.5, flipud=0.5, degrees=90, scale=0.4, translate=0.1,
        hsv_h=0.03, hsv_s=0.6, hsv_v=0.4, mosaic=1.0, close_mosaic=15,
    )


if __name__ == "__main__":
    main()
