"""Per-run Jetson resource usage from one campaign-long tegrastats log.

tegrastats is started once for the whole campaign (with sudo, so that the power rails are printed):
  sudo tegrastats --interval 1000 --logfile <results_root>/tegrastats.log
and execution.tegrastats_log in the config points at that file. Each run's window is
[meta.started_epoch, meta.finished_epoch]; the samples inside it are summarised into columns of
oa3_results.csv. Power rails are read from "NAME <cur>mW/<avg>mW" fields (the current value is used);
without sudo tegrastats prints no rails and those columns stay empty.
"""
from __future__ import annotations
import re
import time
from pathlib import Path

import numpy as np

_TS = re.compile(r"^(\d\d-\d\d-\d{4} \d\d:\d\d:\d\d)")
_RAIL = re.compile(r"\b([A-Z][A-Z0-9_]*) (\d+)mW/(\d+)mW")
_cache: dict = {}


def load(path) -> "dict | None":
    """Parse the log once: epoch, cpu %, gpu %, ram MB, temps and rails as numpy arrays."""
    p = Path(path)
    if not p.exists():
        return None
    key = (str(p), p.stat().st_mtime, p.stat().st_size)
    if key in _cache:
        return _cache[key]
    t, cpu, gpu, emc, ram, gtemp, ctemp, rails = [], [], [], [], [], [], [], []
    with open(p, "r", errors="ignore") as f:
        for line in f:
            m = _TS.match(line)
            if not m:
                continue
            t.append(time.mktime(time.strptime(m.group(1), "%m-%d-%Y %H:%M:%S")))
            c = re.search(r"CPU \[([^\]]*)\]", line)
            loads = [int(x) for x in re.findall(r"(\d+)%@", c.group(1))] if c else []
            cpu.append(np.mean(loads) if loads else np.nan)
            g = re.search(r"GR3D_FREQ (\d+)%", line); gpu.append(float(g.group(1)) if g else np.nan)
            e = re.search(r"EMC_FREQ (\d+)%", line); emc.append(float(e.group(1)) if e else np.nan)
            r = re.search(r"RAM (\d+)/", line); ram.append(float(r.group(1)) if r else np.nan)
            gt = re.search(r"\bGPU@([\d.]+)C", line); gtemp.append(float(gt.group(1)) if gt else np.nan)
            ct = re.search(r"\bCPU@([\d.]+)C", line); ctemp.append(float(ct.group(1)) if ct else np.nan)
            rails.append({k: float(v) for k, v, _ in _RAIL.findall(line)})
    names = sorted({k for d in rails for k in d})
    out = dict(t=np.array(t), cpu=np.array(cpu), gpu=np.array(gpu), emc=np.array(emc), ram=np.array(ram),
               gtemp=np.array(gtemp), ctemp=np.array(ctemp),
               rails={k: np.array([d.get(k, np.nan) for d in rails]) for k in names})
    _cache.clear(); _cache[key] = out
    return out


def run_usage(log_path, start_epoch, end_epoch) -> dict:
    """Summary columns for one run window; empty dict when the log or the window is missing."""
    if not log_path or start_epoch is None or end_epoch is None:
        return {}
    L = load(log_path)
    if L is None or not len(L["t"]):
        return {}
    k = (L["t"] >= int(start_epoch)) & (L["t"] <= end_epoch)
    n = int(k.sum())
    out = {"tegra_samples": n}
    if n == 0:
        return out

    def mean(a):
        return float(np.nanmean(a[k])) if np.isfinite(a[k]).any() else np.nan

    def mx(a):
        return float(np.nanmax(a[k])) if np.isfinite(a[k]).any() else np.nan
    out.update(gpu_util_mean=mean(L["gpu"]), gpu_util_max=mx(L["gpu"]), cpu_util_mean=mean(L["cpu"]),
               cpu_util_max=mx(L["cpu"]), emc_util_mean=mean(L["emc"]), ram_used_mb_max=mx(L["ram"]),
               gpu_temp_max=mx(L["gtemp"]), cpu_temp_max=mx(L["ctemp"]))
    dur = float(end_epoch - start_epoch)
    for name, a in L["rails"].items():
        m = mean(a)
        out["power_%s_mw_mean" % name] = m
        out["energy_%s_j" % name] = m * dur / 1000.0 if m == m else np.nan
    return out
