#!/usr/bin/env python3
"""Merge the precision comparison results into one CSV and two plots.

Inputs:
  --bench FILE           CSV written by bin/bench_detector (one row per model; the last row
                         of each precision is used)
  --map PREC=FILE        JSON written by eval_map.py eval (repeat for each precision)
  --ate FILE             optional CSV with columns precision,sequence,ate_rmse_median
                         (e.g. exported from the oa3 report of each campaign)
Outputs (in --out-dir):
  quant_summary.csv      precision, input_size, engine_size_MB, infer_ms_mean, infer_ms_p95,
                         e2e_ms_mean, fps, gpu_mem_MB, box_mAP50, box_mAP50_95, mask_mAP50_95,
                         ate_rmse_median_<sequence>...
  latency_vs_map.png     end-to-end latency vs mask/box mAP50-95, one point per precision
  ate_per_precision.png  median ATE RMSE per sequence and precision (only with --ate)

Example:
  quant_summary.py --bench bench_detector.csv --map fp32=fp32_map.json --map fp16=fp16_map.json \
      --map int8=int8_map.json --ate ate.csv --out-dir results/quant
"""

import argparse
import csv
import json
import os
import sys

ORDER = ["fp32", "fp16", "int8"]


def read_bench(path):
    rows = {}
    with open(path) as f:
        for r in csv.DictReader(f):
            rows[r["precision"]] = r   # last row of each precision wins
    return rows


def read_ate(path):
    ate, sequences = {}, []
    with open(path) as f:
        for r in csv.DictReader(f):
            ate.setdefault(r["precision"], {})[r["sequence"]] = float(r["ate_rmse_median"])
            if r["sequence"] not in sequences:
                sequences.append(r["sequence"])
    return ate, sequences


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bench", required=True)
    ap.add_argument("--map", action="append", default=[], metavar="PREC=FILE")
    ap.add_argument("--ate")
    ap.add_argument("--out-dir", default=".")
    args = ap.parse_args()

    bench = read_bench(args.bench)
    maps = {}
    for item in args.map:
        prec, _, path = item.partition("=")
        if not path:
            sys.exit("--map expects PREC=FILE, got " + item)
        with open(path) as f:
            maps[prec] = json.load(f)
    ate, sequences = read_ate(args.ate) if args.ate else ({}, [])

    precisions = [p for p in ORDER if p in bench or p in maps or p in ate]
    precisions += sorted((set(bench) | set(maps) | set(ate)) - set(precisions))
    os.makedirs(args.out_dir, exist_ok=True)

    header = ["precision", "input_size", "engine_size_MB", "infer_ms_mean", "infer_ms_p95", "e2e_ms_mean",
              "fps", "gpu_mem_MB", "box_mAP50", "box_mAP50_95", "mask_mAP50_95"]
    header += ["ate_rmse_median_" + s for s in sequences]
    rows = []
    for p in precisions:
        b, m, a = bench.get(p, {}), maps.get(p, {}), ate.get(p, {})
        rows.append([p, b.get("input_size", ""), b.get("model_size_MB", ""), b.get("infer_ms_mean", ""),
                     b.get("infer_ms_p95", ""), b.get("e2e_ms_mean", ""), b.get("fps", ""),
                     b.get("gpu_mem_MB", ""), m.get("box_mAP50", ""), m.get("box_mAP50_95", ""),
                     m.get("mask_mAP50_95", "")] + [a.get(s, "") for s in sequences])
    out_csv = os.path.join(args.out_dir, "quant_summary.csv")
    with open(out_csv, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    print("Wrote " + out_csv)

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed: no plots")
        return

    pts = [(p, float(bench[p]["e2e_ms_mean"]), maps[p]) for p in precisions if p in bench and p in maps]
    if pts:
        fig, ax = plt.subplots(figsize=(5, 4))
        for key, marker in (("mask_mAP50_95", "o"), ("box_mAP50_95", "s")):
            ax.plot([t for _, t, _ in pts], [m[key] for _, _, m in pts], marker=marker, linestyle="",
                    label=key.replace("_", " "))
        for p, t, m in pts:
            ax.annotate(p, (t, m["mask_mAP50_95"]), textcoords="offset points", xytext=(5, 5))
        ax.set_xlabel("end-to-end detection latency [ms]")
        ax.set_ylabel("mAP50-95")
        ax.legend()
        ax.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(args.out_dir, "latency_vs_map.png"), dpi=150)
        print("Wrote latency_vs_map.png")

    if ate and sequences:
        fig, ax = plt.subplots(figsize=(max(5, 1.2 * len(sequences)), 4))
        width = 0.8 / max(1, len(precisions))
        for i, p in enumerate(precisions):
            xs = [k + i * width for k in range(len(sequences))]
            ys = [ate.get(p, {}).get(s, float("nan")) for s in sequences]
            ax.bar(xs, ys, width, label=p)
        ax.set_xticks([k + 0.4 - width / 2 for k in range(len(sequences))])
        ax.set_xticklabels(sequences, rotation=30, ha="right")
        ax.set_ylabel("median ATE RMSE")
        ax.legend()
        fig.tight_layout()
        fig.savefig(os.path.join(args.out_dir, "ate_per_precision.png"), dpi=150)
        print("Wrote ate_per_precision.png")


if __name__ == "__main__":
    main()
