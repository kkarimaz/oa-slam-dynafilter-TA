#!/usr/bin/env python3
"""Box and mask mAP of a YOLOv8n-seg engine/ONNX, evaluated on its C++ detections.

The detections come from `bin/bench_detector <model> <list> --dump <file>`, so they go
through exactly the preprocessing, thresholds (score 0.5, NMS 0.45) and mask decoding
used in SLAM. Because of the 0.5 score threshold the mAP is lower than the usual
ultralytics number (computed at 0.001); it is comparable across precisions, not with
published values.

Steps:
  1. image list of a COCO-format validation set:
       eval_map.py list --ann instances_val2017.json --images val2017/ --out val_list.txt [--max 500]
  2. detections, once per model:
       bin/bench_detector yolov8n-seg-640-int8.engine val_list.txt --dump int8.jsonl
  3. mAP:
       eval_map.py eval --ann instances_val2017.json --dump int8.jsonl --out int8_map.json

Needs pycocotools (pip3 install pycocotools).
"""

import argparse
import json
import os
import random
import sys

import numpy as np

# Class index of the model (COCO-80 order) -> COCO category id
COCO80_TO_91 = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
                27, 28, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 46, 47, 48, 49, 50, 51,
                52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 67, 70, 72, 73, 74, 75, 76, 77,
                78, 79, 80, 81, 82, 84, 85, 86, 87, 88, 89, 90]


def cmd_list(args):
    with open(args.ann) as f:
        ann = json.load(f)
    names = sorted(img["file_name"] for img in ann["images"])
    if args.max and len(names) > args.max:
        names = sorted(random.Random(args.seed).sample(names, args.max))
    with open(args.out, "w") as f:
        f.writelines(os.path.join(args.images, n) + "\n" for n in names)
    print("Wrote %d image paths to %s" % (len(names), args.out))


def load_dump(path):
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def to_coco_results(records, coco):
    from pycocotools import mask as mask_utils

    by_name = {img["file_name"]: img["id"] for img in coco.dataset["images"]}
    results, missing = [], 0
    for rec in records:
        image_id = by_name.get(os.path.basename(rec["image"]))
        if image_id is None:
            missing += 1
            continue
        h, w = rec["height"], rec["width"]
        for d in rec["detections"]:
            x1, y1, x2, y2 = d["bbox"]
            res = {"image_id": image_id, "category_id": COCO80_TO_91[d["class"]],
                   "bbox": [x1, y1, x2 - x1, y2 - y1], "score": d["score"]}
            polys = [p for p in d["polygons"] if len(p) >= 6]
            if polys:
                rle = mask_utils.merge(mask_utils.frPyObjects(polys, h, w))
            else:
                # no mask: an empty one, so the detection still counts for the mask mAP
                rle = mask_utils.encode(np.zeros((h, w), dtype=np.uint8, order="F"))
            rle["counts"] = rle["counts"].decode("ascii")
            res["segmentation"] = rle
            results.append(res)
    if missing:
        print("Warning: %d images of the dump are not in the annotation file" % missing)
    return results, sorted({by_name[os.path.basename(r["image"])] for r in records
                            if os.path.basename(r["image"]) in by_name})


def cmd_eval(args):
    try:
        from pycocotools.coco import COCO
        from pycocotools.cocoeval import COCOeval
    except ImportError:
        sys.exit("pycocotools is required: pip3 install pycocotools")

    coco = COCO(args.ann)
    records = load_dump(args.dump)
    results, image_ids = to_coco_results(records, coco)
    if not results:
        sys.exit("no detection to evaluate")
    dt = coco.loadRes(results)

    out = {"dump": os.path.abspath(args.dump), "annotations": os.path.abspath(args.ann),
           "n_images": len(image_ids), "n_detections": len(results),
           "note": "C++ pipeline detections (score >= 0.5, NMS 0.45)"}
    for iou_type, key in (("bbox", "box"), ("segm", "mask")):
        ev = COCOeval(coco, dt, iou_type)
        ev.params.imgIds = image_ids   # only the images that were run
        ev.evaluate()
        ev.accumulate()
        print("== %s" % key)
        ev.summarize()
        out[key + "_mAP50_95"] = float(ev.stats[0])
        out[key + "_mAP50"] = float(ev.stats[1])
    with open(args.out, "w") as f:
        json.dump(out, f, indent=2)
    print("Wrote " + args.out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("list", help="write the image list of a COCO-format set")
    p.add_argument("--ann", required=True)
    p.add_argument("--images", required=True, help="folder of the images of the annotation file")
    p.add_argument("--out", required=True)
    p.add_argument("--max", type=int, default=0, help="random subset of this size (0 = all)")
    p.add_argument("--seed", type=int, default=0)
    p.set_defaults(func=cmd_list)
    p = sub.add_parser("eval", help="box and mask mAP of a bench_detector dump")
    p.add_argument("--ann", required=True)
    p.add_argument("--dump", required=True)
    p.add_argument("--out", required=True, help="JSON with the mAP values")
    p.set_defaults(func=cmd_eval)
    args = ap.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
