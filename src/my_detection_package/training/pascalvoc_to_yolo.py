#!/usr/bin/env python3
"""Compile PascalVOC cone annotations (from one or more scattered sources) into a
single ultralytics-YOLO dataset.

Handles the messy real case: annotations in several folders, images in different
folders, the same frame annotated by multiple people. It indexes every image,
matches each annotation to its image by filename, DEDUPES by image, and
normalises every label to TOR27_dv's class order -
    blue = 0, yellow = 1, orange = 2
- which is what cone_detection_node / yolo_node expect (blue_class=0,
yellow_class=1), so the trained best.pt drops straight in.

Example - reproduce the Team Ojas archive compile (Linux paths):
    python3 pascalvoc_to_yolo.py \
      --ann-root "All DRIVERLESS/1. Perception/Object Detection/pascalvocojas1 (1)/Annotations" \
      --ann-root "All DRIVERLESS/OJAS -1" \
      --img-root "All DRIVERLESS/1. Perception/Object Detection/pascalvocojas1 (1)/JPEGImages" \
      --img-root "All DRIVERLESS/OJAS -1" \
      --out-dir ~/cone_dataset_compiled --val-split 0.2

Simple single-folder case (e.g. a clean Roboflow/sim export):
    python3 pascalvoc_to_yolo.py --ann-root DATA/Annotations --img-root DATA/JPEGImages --out-dir out

Stdlib only.
"""

import argparse
import os
import random
import shutil
import xml.etree.ElementTree as ET

CLASS_MAP = {
    "blue cone": 0, "blue": 0,
    "yellow cone": 1, "yellow": 1,
    "orange cone": 2, "orange": 2, "big orange cone": 2,
}
NAMES = ["blue", "yellow", "orange"]
IMG_EXT = (".jpg", ".jpeg", ".png")
SKIP = ("new folder", "yolov5", "__pycache__")


def index_images(roots):
    idx = {}
    for root in roots:
        for dirpath, _, files in os.walk(root):
            if any(s in dirpath.lower() for s in SKIP):
                continue
            for f in files:
                if f.lower().endswith(IMG_EXT):
                    idx.setdefault(f.lower(), os.path.join(dirpath, f))
    return idx


def gather_xmls(roots):
    out = []
    for root in roots:
        for dirpath, _, files in os.walk(root):
            if "yolov5" in dirpath.lower():
                continue
            out += [os.path.join(dirpath, f) for f in files if f.lower().endswith(".xml")]
    return out


def compile_dataset(ann_roots, img_roots, out_dir, val_split, seed=0):
    imgs = index_images(img_roots)
    xmls = gather_xmls(ann_roots)
    records, seen = [], set()
    dup = miss = empty = 0

    for xf in xmls:
        try:
            root = ET.parse(xf).getroot()
        except Exception:
            continue
        if root.tag != "annotation":
            continue
        fname = (root.findtext("filename") or "").strip()
        if not fname:
            continue
        key = fname.lower()
        if key in seen:
            dup += 1
            continue
        size = root.find("size")
        if size is None:
            continue
        w, h = float(size.findtext("width") or 0), float(size.findtext("height") or 0)
        if w <= 0 or h <= 0:
            continue
        img = imgs.get(key)
        if img is None:
            stem = os.path.splitext(key)[0]
            for e in IMG_EXT:
                if stem + e in imgs:
                    img = imgs[stem + e]
                    break
        if img is None:
            miss += 1
            continue
        lines = []
        for obj in root.findall("object"):
            name = (obj.findtext("name") or "").strip().lower()
            cls = CLASS_MAP.get(name)
            if cls is None:
                continue
            try:
                b = obj.find("bndbox")
                x1, y1 = float(b.findtext("xmin")), float(b.findtext("ymin"))
                x2, y2 = float(b.findtext("xmax")), float(b.findtext("ymax"))
            except (TypeError, ValueError, AttributeError):
                continue   # malformed box: skip the object, not the whole compile
            cx, cy, bw, bh = (x1 + x2) / 2 / w, (y1 + y2) / 2 / h, (x2 - x1) / w, (y2 - y1) / h
            if bw <= 0 or bh <= 0 or not (0 <= cx <= 1 and 0 <= cy <= 1):
                continue
            lines.append("%d %.6f %.6f %.6f %.6f" % (cls, cx, cy, bw, bh))
        if not lines:
            empty += 1
            continue
        seen.add(key)
        records.append((img, fname, lines))

    random.Random(seed).shuffle(records)
    n_val = int(len(records) * val_split)
    for s in ("train", "val"):
        os.makedirs(os.path.join(out_dir, "images", s), exist_ok=True)
        os.makedirs(os.path.join(out_dir, "labels", s), exist_ok=True)
    counts = [0, 0, 0]
    for i, (img, fname, lines) in enumerate(records):
        split = "val" if i < n_val else "train"
        stem = os.path.splitext(fname)[0]
        shutil.copy(img, os.path.join(out_dir, "images", split, fname))
        with open(os.path.join(out_dir, "labels", split, stem + ".txt"), "w") as f:
            f.write("\n".join(lines))
        for ln in lines:
            counts[int(ln[0])] += 1

    with open(os.path.join(out_dir, "data.yaml"), "w") as f:
        f.write("path: %s\ntrain: images/train\nval: images/val\n\n" % os.path.abspath(out_dir))
        f.write("nc: %d\nnames: [%s]\n" % (len(NAMES), ", ".join(NAMES)))

    print("compiled %d images (train %d / val %d)  boxes: blue=%d yellow=%d orange=%d"
          % (len(records), len(records) - n_val, n_val, *counts))
    print("dropped: dup=%d image-missing=%d empty=%d" % (dup, miss, empty))
    print("wrote %s/data.yaml" % out_dir)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ann-root", action="append", required=True, help="dir(s) to recurse for *.xml")
    ap.add_argument("--img-root", action="append", required=True, help="dir(s) to recurse for images")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--val-split", type=float, default=0.2)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    compile_dataset(a.ann_root, a.img_root, a.out_dir, a.val_split, a.seed)


if __name__ == "__main__":
    main()
