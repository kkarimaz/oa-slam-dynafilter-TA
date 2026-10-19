"""Significance tests for the OA-3 ablation, with Holm correction and the retry sensitivity analysis.

Usage:
  python -m oa3.stats --config oa3_config.yaml        (after oa3.evaluate; reads oa3_results.csv)

Protocol (Bu Ika, 2026-10-17): an ablation effect is claimed only when the MAIN test and the
SENSITIVITY test both give a Holm-adjusted p < alpha (0.05).
  * main test       : the measured metric (default ate_rmse) of every completed run;
  * sensitivity test: identical, except that every run from a slot that needed a repeat
                      (retried = 1, see INCOMPLETE_ATTEMPTS.tsv) is given the worst rank
                      (metric = +inf), so a selection effect from the repeats can only hurt the cell.
Holm is applied over all comparisons (one family per test).

Tests (stats.test in the config):
  * stratified_rank (default): one test per comparison over all sequences together. Within each
    sequence the runs of both cells are ranked; the statistic is the van Elteren sum of the cell's rank
    sums weighted by 1/(n_s+1); p is a two-sided permutation p-value with labels permuted within each
    sequence (exact, by convolving the per-sequence distributions, while every sequence has at most
    stats.exact_limit label assignments; otherwise Monte Carlo with
    stats.n_permutations draws and the +1 correction).
  * mannwhitney: an exact two-sided Mann-Whitney U test per (comparison, sequence). With 3 vs 3 runs
    the smallest attainable p is 0.10 and with 5 vs 5 it is 0.0079, so no per-sequence comparison can
    pass Holm over many tests; this option is kept for reference.
Comparisons: every cell against the default cell, plus the pairs in stats.extra_comparisons
(e.g. [P1best_P2low, P1_loose] isolates the N_obs change under the loose gate).
Writes oa3_stats.csv and OA3_stats.md in the results folder.
"""
from __future__ import annotations
import argparse, csv, itertools, math, sys
from pathlib import Path

import numpy as np
from scipy.stats import mannwhitneyu

from .common import load_config, results_root, cells, log


def holm(p: list) -> list:
    """Holm step-down adjusted p-values (same order as the input)."""
    m = len(p)
    order = sorted(range(m), key=lambda i: p[i])
    adj, running = [0.0] * m, 0.0
    for r, i in enumerate(order):
        running = max(running, min(1.0, (m - r) * p[i]))
        adj[i] = running
    return adj


def _ranks(x: np.ndarray) -> np.ndarray:
    """Average ranks (1-based); +inf values tie with each other at the top."""
    order = np.argsort(x, kind="mergesort")
    r = np.empty(len(x)); r[order] = np.arange(1, len(x) + 1)
    for v in np.unique(x):
        k = x == v
        if k.sum() > 1:
            r[k] = r[k].mean()
    return r


def stratified_rank_test(strata: list, exact_limit: int, n_perm: int, seed: int = 0) -> "tuple[float, float]":
    """strata: list of (a, b) arrays (cell, reference) per sequence. Returns (statistic, two-sided p)."""
    parts = []  # per stratum: ranks of the pooled runs, n_a, weight
    for a, b in strata:
        if len(a) == 0 or len(b) == 0:
            continue
        x = np.concatenate([a, b])
        parts.append((_ranks(x), len(a), 1.0 / (len(x) + 1)))
    if not parts:
        return float("nan"), float("nan")
    # centred statistic: sum_s w_s * (R_s - E[R_s]); two-sided = |T| as extreme as observed
    means = [w * na * (len(r) + 1) / 2.0 for r, na, w in parts]
    t_obs = sum(w * r[:na].sum() for r, na, w in parts) - sum(means)
    n_total = 1
    for r, na, _ in parts:
        n_total *= math.comb(len(r), na)
    # exact by convolving per-stratum distributions: cost grows with each stratum's C(n, n_a), not their product
    if max(math.comb(len(r), na) for r, na, _ in parts) <= exact_limit:
        # exact: distribution of each stratum's weighted rank sum, convolved over strata
        dist = {0.0: 1}
        for (r, na, w), mu in zip(parts, means):
            sums = {}
            for comb in itertools.combinations(range(len(r)), na):
                v = round(w * r[list(comb)].sum() - mu, 10)
                sums[v] = sums.get(v, 0) + 1
            new = {}
            for a_, ca in dist.items():
                for b_, cb in sums.items():
                    k = round(a_ + b_, 10)
                    new[k] = new.get(k, 0) + ca * cb
            dist = new
        extreme = sum(c for v, c in dist.items() if abs(v) >= abs(t_obs) - 1e-9)
        return t_obs, extreme / n_total
    rng = np.random.default_rng(seed)
    hits = 0
    for _ in range(n_perm):
        t = 0.0
        for (r, na, w), mu in zip(parts, means):
            t += w * rng.permutation(r)[:na].sum() - mu
        hits += abs(t) >= abs(t_obs) - 1e-9
    return t_obs, (hits + 1) / (n_perm + 1)


def load_rows(path: Path) -> list:
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def values(rows, seq, cell, metric, worst_retried) -> np.ndarray:
    out = []
    for r in rows:
        if r["seq"] != seq or r["cell"] != cell:
            continue
        v = float(r[metric]) if r.get(metric) not in (None, "", "nan") else float("nan")
        if worst_retried and str(r.get("retried", "0")) in ("1", "True", "true"):
            v = float("inf")
        if v == v:
            out.append(v)
    return np.array(out)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True)
    a = ap.parse_args()
    cfg = load_config(a.config)
    st = cfg.get("stats") or {}
    metric = st.get("metric", "ate_rmse")
    test = st.get("test", "stratified_rank")
    alpha = float(st.get("alpha", 0.05))
    exact_limit, n_perm = int(st.get("exact_limit", 200_000)), int(st.get("n_permutations", 200_000))
    rr = results_root(cfg)
    rows = load_rows(rr / "oa3_results.csv")
    default = cfg["ablation"].get("default_cell_name", "default")
    C = list(cells(cfg).keys())
    pairs = [(c, default) for c in C if c != default] + [tuple(p) for p in (st.get("extra_comparisons") or [])]
    seqs = [s for s in cfg["datasets"] if s not in (st.get("exclude_sequences") or [])]
    if not pairs:
        log("no comparisons (only the default cell): nothing to test"); return 0

    results = []
    for kind, worst in (("main", False), ("sensitivity", True)):
        for c, ref in pairs:
            strata = [(values(rows, s, c, metric, worst), values(rows, s, ref, metric, worst)) for s in seqs]
            n_ret = sum(1 for r in rows if r["cell"] in (c, ref) and r["seq"] in seqs and str(r.get("retried", "0")) in ("1", "True", "true"))
            if test == "mannwhitney":
                for s, (x, y) in zip(seqs, strata):
                    p = mannwhitneyu(x, y, alternative="two-sided", method="exact").pvalue if len(x) and len(y) else float("nan")
                    results.append(dict(test=kind, cell=c, reference=ref, sequence=s, n_cell=len(x), n_ref=len(y),
                                        median_cell=float(np.median(x)) if len(x) else np.nan,
                                        median_ref=float(np.median(y)) if len(y) else np.nan, statistic=np.nan, p=p, retried_runs=n_ret))
            else:
                t, p = stratified_rank_test(strata, exact_limit, n_perm)
                mc = [float(np.median(x)) for x, _ in strata if len(x)]
                mr = [float(np.median(y)) for _, y in strata if len(y)]
                results.append(dict(test=kind, cell=c, reference=ref, sequence="+".join(seqs),
                                    n_cell=sum(len(x) for x, _ in strata), n_ref=sum(len(y) for _, y in strata),
                                    median_cell=float(np.mean(mc)) if mc else np.nan, median_ref=float(np.mean(mr)) if mr else np.nan,
                                    statistic=t, p=p, retried_runs=n_ret))
    for kind in ("main", "sensitivity"):
        idx = [i for i, r in enumerate(results) if r["test"] == kind and r["p"] == r["p"]]
        adj = holm([results[i]["p"] for i in idx])
        for i, q in zip(idx, adj):
            results[i]["p_holm"] = q
    for r in results:
        r.setdefault("p_holm", np.nan)
    key = lambda r: (r["cell"], r["reference"], r["sequence"])
    sens = {key(r): r for r in results if r["test"] == "sensitivity"}
    for r in results:
        if r["test"] == "main":
            s = sens.get(key(r))
            r["effect_claimed"] = int(r["p_holm"] < alpha and s is not None and s["p_holm"] < alpha)

    out = rr / "oa3_stats.csv"
    fields = ["test", "cell", "reference", "sequence", "n_cell", "n_ref", "median_cell", "median_ref", "statistic", "p", "p_holm",
              "effect_claimed", "retried_runs"]
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore"); w.writeheader()
        for r in results: w.writerow(r)
    md = ["# OA-3 significance tests", "",
          "Metric `%s`; test `%s`; Holm over %d comparisons per family; alpha %.2f. "
          "An effect is claimed only when the main and the sensitivity test (retried slots ranked worst) both give p_Holm < alpha."
          % (metric, test, len([r for r in results if r["test"] == "main"]), alpha), "",
          "Sequences: %s. `median` = %s." % (", ".join(seqs), "median of the runs" if test == "mannwhitney" else "mean over sequences of the per-sequence median"), "",
          "| cell | reference | sequence | n | median cell | median ref | p (main) | p_Holm (main) | p_Holm (sensitivity) | retried runs | effect claimed |",
          "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in results:
        if r["test"] != "main":
            continue
        s = sens.get(key(r), {})
        md.append("| `%s` | `%s` | %s | %d/%d | %.4f | %.4f | %.4g | %.4g | %.4g | %d | %s |" % (
            r["cell"], r["reference"], r["sequence"], r["n_cell"], r["n_ref"], r["median_cell"], r["median_ref"], r["p"], r["p_holm"],
            s.get("p_holm", float("nan")), r["retried_runs"], "**yes**" if r["effect_claimed"] else "no"))
    (rr / "OA3_stats.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    log("wrote %s and %s" % (out, rr / "OA3_stats.md"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
