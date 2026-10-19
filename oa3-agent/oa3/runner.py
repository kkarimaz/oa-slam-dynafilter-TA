"""Run the OA-3 ablation matrix: cells x sequences x repeated runs, interleaved, resumable.

Usage:
  python -m oa3.runner --config oa3_config.yaml [--dry-run] [--mock] [--only-cells A,B] [--only-seqs s1,s2] [--runs N]

Each run gets its own folder  <results_root>/<sequence>/<cell>/runNN/  containing
  run.log (stdout+stderr of the executable), meta.json, and everything the run wrote into <cwd>/<out_name>/
  (camera_poses_<out_name>_tum.txt, keyframes_poses_..., map_objects_....txt, ...).
Completeness (Bu Ika's protocol, 2026-10-17): a run is COMPLETE when every frame of rgb.txt was processed
(one FRAME line per frame in run.log) and the trajectory has exactly one row per frame. The exit code is
recorded but not used to decide. An incomplete run (crash, hang, timeout, interrupted session, failed start)
is moved to <results_root>/_incomplete/ and logged in INCOMPLETE_ATTEMPTS.tsv, and the SAME slot
(sequence, cell, run) is repeated until it is complete before the schedule moves on -- also on resume.
A hang is detected when run.log does not grow for execution.stall_timeout_s (300 s) or the run exceeds
execution.run_timeout_s (3600 s); oa-slam is then killed and the run repeated.
Safeguards (runner stops, exit code 3, so that a technical fault is reported instead of hidden):
  * one slot still incomplete after execution.max_attempts_per_slot (5) attempts;
  * more than max(execution.max_retried_slots_min (2), execution.max_retried_slots_rel (10 %) of the plan)
    slots needed a repeat.
A COMPLETE run is never repeated, whatever its ATE, coverage or exit code: it is a result.
A slot is skipped on re-invocation when its meta.json says complete (resume).
Never run two instances at the same time: OA-SLAM replays sequences at sensor rate and both would share the CPU.
"""
from __future__ import annotations
import argparse, csv, json, math, os, re, shutil, signal, subprocess, sys, time
from pathlib import Path
from .common import (load_config, resolve, resolve_in_root, results_root, cells, effective_env, fmt, md5, git_hash,
                     count_lines, trajectory_stats, platform_info, log, write_json, read_json)


# ----------------------------------------------------------------------------- plan
def build_plan(cfg: dict, only_cells=None, only_seqs=None, runs=None):
    C = cells(cfg)
    if only_cells:
        C = {k: v for k, v in C.items() if k in only_cells}
    seqs = list(cfg["datasets"].keys())
    if only_seqs:
        seqs = [s for s in seqs if s in only_seqs]
    N = int(runs or cfg["ablation"].get("runs_per_cell", 3))
    plan = []
    if cfg["execution"].get("interleave", True):
        for s in seqs:
            for i in range(1, N + 1):
                for c in C:
                    plan.append((s, c, i))
    else:
        for c in C:
            for s in seqs:
                for i in range(1, N + 1):
                    plan.append((s, c, i))
    return plan, C


def run_dir(cfg: dict, seq: str, cell: str, i: int) -> Path:
    return results_root(cfg) / seq / cell / ("run%02d" % i)


def out_name(seq: str, cell: str, i: int) -> str:
    return "%s__%s__run%02d" % (seq, cell, i)


def is_done(rd: Path) -> bool:
    m = rd / "meta.json"
    if not m.exists():
        return False
    try:
        meta = read_json(m)
    except Exception:
        return False
    traj = meta.get("trajectory")
    return bool(meta.get("complete")) and bool(traj) and (rd / traj).exists() and meta.get("status") in ("ok", "low_coverage")


# ----------------------------------------------------------------------------- completeness / incomplete attempts
ATTEMPT_FIELDS = ["time", "seq", "cell", "run", "attempt", "reason", "exit_code", "frames_done", "frames_expected",
                  "trajectory_rows", "wall_s", "moved_to"]


def frames_processed(log_path: Path) -> int:
    """Number of FRAME lines (one per processed frame) in run.log."""
    if not log_path.exists():
        return 0
    rx = re.compile(r"^FRAME\s+\d+")
    with open(log_path, "r", encoding="utf-8", errors="ignore") as f:
        return sum(1 for line in f if rx.match(line))


def attempts_file(cfg: dict) -> Path:
    return results_root(cfg) / "INCOMPLETE_ATTEMPTS.tsv"


def incomplete_counts(cfg: dict) -> dict:
    """(seq, cell, run) -> number of incomplete attempts recorded so far (survives resume)."""
    out = {}
    p = attempts_file(cfg)
    if p.exists():
        with open(p, newline="", encoding="utf-8") as f:
            for r in csv.DictReader(f, delimiter="\t"):
                k = (r["seq"], r["cell"], int(r["run"]))
                out[k] = out.get(k, 0) + 1
    return out


def record_incomplete(cfg: dict, seq: str, cell: str, i: int, rd: Path, info: dict) -> None:
    """Move an incomplete run folder to _incomplete/ and append it to INCOMPLETE_ATTEMPTS.tsv."""
    attempt = incomplete_counts(cfg).get((seq, cell, i), 0) + 1
    dst = results_root(cfg) / "_incomplete" / seq / cell / ("run%02d__attempt%d__%s" % (i, attempt, time.strftime("%Y%m%d-%H%M%S")))
    dst.parent.mkdir(parents=True, exist_ok=True)
    if rd.exists():
        shutil.move(str(rd), str(dst))
    p = attempts_file(cfg)
    new = not p.exists()
    with open(p, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=ATTEMPT_FIELDS, delimiter="\t")
        if new:
            w.writeheader()
        w.writerow(dict(time=time.strftime("%Y-%m-%d %H:%M:%S"), seq=seq, cell=cell, run=i, attempt=attempt,
                        reason=info.get("reason", ""), exit_code=info.get("exit_code", ""),
                        frames_done=info.get("frames_done", ""), frames_expected=info.get("frames_expected", ""),
                        trajectory_rows=info.get("trajectory_rows", ""), wall_s=info.get("wall_s", ""),
                        moved_to=str(dst.relative_to(results_root(cfg)))))
    log("     INCOMPLETE %s %s run%02d attempt %d: %s -> %s" % (seq, cell, i, attempt, info.get("reason"), dst))


def parse_effective(log_path: Path, pattern: str) -> dict:
    out = {}
    if not log_path.exists():
        return out
    rx = re.compile(pattern)
    with open(log_path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            m = rx.search(line)
            if m and len(m.groups()) >= 2:
                out[m.group(1)] = m.group(2)
    return out


# ----------------------------------------------------------------------------- detection-side cells
def filtered_detections(cfg: dict, seq: str, cname: str, cell: dict) -> Path:
    """Return the detection JSON to use for this cell (filtered copy for min_score / drop_categories cells)."""
    src = resolve(cfg, cfg["datasets"][seq]["det_json"])
    if cell.get("min_score") is None and not cell.get("drop_categories"):
        return src
    from .filter_detections import filter_file
    dst_dir = results_root(cfg) / "_detections"
    dst_dir.mkdir(parents=True, exist_ok=True)
    dst = dst_dir / ("%s__%s.json" % (seq, cname))
    if not dst.exists():
        st = filter_file(src, dst, min_score=cell.get("min_score"), drop_categories=cell.get("drop_categories"))
        log("filtered detections for %s/%s: kept %d of %d detections -> %s" % (seq, cname, st["kept"], st["total"], dst))
    return dst


# ----------------------------------------------------------------------------- one run
def execute(cfg: dict, seq: str, cname: str, cell: dict, i: int, mock: bool, dry: bool) -> dict:
    pr, ex = cfg["project"], cfg["execution"]
    d = cfg["datasets"][seq]
    root = resolve(cfg, pr.get("oa_slam_root")) or Path(cfg["_base"])
    rd = run_dir(cfg, seq, cname, i)
    if is_done(rd):
        return {"seq": seq, "cell": cname, "run": i, "status": "skipped (done)"}
    if rd.exists() and not dry:
        # left over by an interrupted session (power cut, killed runner, ...): an incomplete attempt
        m = {}
        try:
            m = read_json(rd / "meta.json")
        except Exception:
            pass
        record_incomplete(cfg, seq, cname, i, rd, dict(reason=m.get("end_reason") or "interrupted (found at resume)",
                                                       exit_code=m.get("exit_code", ""), frames_done=frames_processed(rd / "run.log"),
                                                       frames_expected=count_lines(resolve(cfg, d.get("frames_list"))),
                                                       trajectory_rows=m.get("trajectory_rows", ""), wall_s=m.get("wall_s", "")))
    rd.mkdir(parents=True, exist_ok=True)

    exe = resolve_in_root(cfg, pr.get("executable"))
    voc = resolve_in_root(cfg, pr.get("vocabulary"))
    ign = resolve_in_root(cfg, cell.get("ignore_file") or pr.get("ignore_file"))
    det = filtered_detections(cfg, seq, cname, cell) if not dry else resolve(cfg, d["det_json"])
    on = out_name(seq, cname, i)
    fields = dict(exe=str(exe or ""), vocab=str(voc or ""), yaml=str(resolve(cfg, d.get("yaml")) or ""),
                  seq_dir=str(resolve(cfg, d.get("seq_dir")) or ""), frames_list=str(resolve(cfg, d.get("frames_list")) or ""),
                  det_json=str(det or ""), ignore_file=str(ign or ""), reloc_mode=str(pr.get("reloc_mode", "points")),
                  out_name=on, show_viewer=str(pr.get("show_viewer", 0)))
    cmd = fmt(pr["arg_template"], **fields)
    if mock:
        mock_py = Path(__file__).resolve().parent.parent / "tools" / "mock_oa_slam.py"
        cmd = "%s %s %s" % (sys.executable, mock_py, cmd.split(" ", 1)[1] if " " in cmd else "")
    cwd = rd if str(ex.get("cwd", "oa_slam_root")) == "run_dir" else root
    env = dict(os.environ)
    eff = effective_env(cfg, cell)
    env.update(eff)
    env["OA3_RUN_DIR"] = str(rd)
    env["OA3_OUT_NAME"] = on

    meta = dict(seq=seq, dataset=d.get("dataset"), set=d.get("set"), cell=cname, run=i, out_name=on, cmd=cmd, cwd=str(cwd),
                env_overrides=eff, cell_spec={k: v for k, v in cell.items() if k != "env"},
                det_json=str(det), det_md5=md5(det), git_head=git_hash(root), started=time.strftime("%Y-%m-%d %H:%M:%S"))
    if dry:
        log("DRY  %-22s %-12s run%02d  env=%s" % (seq, cname, i, eff))
        return {"seq": seq, "cell": cname, "run": i, "status": "dry"}

    # remove stale outputs so that a crash cannot be mistaken for a result
    sub = fmt(pr.get("output_subdir", "{out_name}"), out_name=on)
    if sub:
        shutil.rmtree(cwd / sub, ignore_errors=True)
    for fn in pr.get("output_files") or []:
        try:
            (cwd / fmt(fn, out_name=on)).unlink()
        except FileNotFoundError:
            pass

    attempt = incomplete_counts(cfg).get((seq, cname, i), 0) + 1
    log("RUN  %-22s %-12s run%02d  attempt %d  env=%s" % (seq, cname, i, attempt, eff))
    stall_s = float(ex.get("stall_timeout_s", 300))
    limit_s = float(ex.get("run_timeout_s", 3600))
    end_reason = "exited"
    t0 = time.time()
    meta.update(attempt=attempt, started_epoch=round(t0, 3))
    write_json(rd / "meta.json", meta)          # marks the slot as started (detected on resume if interrupted)
    log_path = rd / "run.log"
    with open(log_path, "w", encoding="utf-8") as lf:
        lf.write("# cmd: %s\n# cwd: %s\n# env: %s\n" % (cmd, cwd, json.dumps(eff)))
        lf.flush()
        try:
            # start_new_session=True puts the shell (shell=True's direct child) and everything
            # it spawns (the real oa-slam process) in their own process group.
            proc = subprocess.Popen(cmd, shell=True, cwd=str(cwd), env=env, stdout=lf, stderr=subprocess.STDOUT,
                                    start_new_session=True)
        except OSError as e:
            proc, code, end_reason = None, None, "failed to start: %s" % e
        if proc is not None:
            last_size, last_change = -1, t0
            while True:
                code = proc.poll()
                if code is not None:
                    break
                now = time.time()
                size = log_path.stat().st_size
                if size != last_size:
                    last_size, last_change = size, now
                if now - last_change > stall_s:
                    end_reason = "hang: run.log did not grow for %.0f s" % stall_s
                elif now - t0 > limit_s:
                    end_reason = "timeout: run exceeded %.0f s" % limit_s
                if end_reason != "exited":
                    # subprocess.run()/Popen.kill() only signal the direct child (the shell with
                    # shell=True); the real oa-slam process is left running and orphaned. Observed
                    # directly: a "timed out" run's oa-slam process was still alive and burning 100%
                    # CPU 9+ hours later, and further runs piled up the same way, pushing the machine
                    # into heavy swapping. Kill the whole process group instead.
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    proc.wait()
                    code = -9
                    lf.write("\n[oa3] %s (process group killed)\n" % end_reason)
                    break
                time.sleep(2)
    wall = time.time() - t0

    # collect outputs: <cwd>/<out_name>/* and any flat files
    if sub and (cwd / sub).is_dir() and (cwd / sub).resolve() != rd.resolve():
        for p in (cwd / sub).iterdir():
            shutil.move(str(p), str(rd / p.name))
        shutil.rmtree(cwd / sub, ignore_errors=True)
    for fn in pr.get("output_files") or []:
        src = cwd / fmt(fn, out_name=on)
        if src.exists():
            shutil.move(str(src), str(rd / src.name))

    traj = fmt(pr.get("trajectory_for_eval", "camera_poses_{out_name}_tum.txt"), out_name=on)
    frames = count_lines(resolve(cfg, d.get("frames_list")))
    ts = trajectory_stats(rd / traj)
    coverage = (ts["tracked"] / frames) if frames else None
    done = frames_processed(log_path)
    complete = bool(frames) and done >= frames and ts["rows"] == frames
    if complete:
        # exit code is not the criterion: a crash after the full trajectory was written is a result
        status = "low_coverage" if (coverage is not None and coverage < float(ex.get("min_frame_coverage", 0.9))) else "ok"
    else:
        status = "incomplete"
        if end_reason == "exited":
            end_reason = "exited with code %s before the last frame" % code
    eff_log = parse_effective(rd / "run.log", cfg["evaluation"].get("log_patterns", {}).get("effective", r"^EFFECTIVE\s+(\w+)\s*=\s*(\S+)"))
    # sanity: the executable must echo the values we asked for (otherwise the parameter is NOT exposed)
    mismatch = {k: (v, eff_log.get(k)) for k, v in eff.items() if k in eff_log and abs(float(eff_log[k]) - float(v)) > 1e-9} if eff_log else {}
    meta.update(exit_code=code, end_reason=end_reason, wall_s=round(wall, 1), frames=frames, frames_done=done,
                complete=complete, retried=attempt > 1, trajectory=traj, trajectory_rows=ts["rows"],
                tracked_rows=ts["tracked"], coverage=None if coverage is None else round(coverage, 4), status=status,
                effective_from_log=eff_log, effective_mismatch=mismatch, finished=time.strftime("%Y-%m-%d %H:%M:%S"),
                finished_epoch=round(time.time(), 3))
    write_json(rd / "meta.json", meta)
    log("     -> %s exit=%s wall=%.0fs frames=%d/%d coverage=%s effective=%s%s" % (
        status, code, wall, done, frames, "n/a" if coverage is None else round(coverage, 3), eff_log,
        "  !! MISMATCH %s" % mismatch if mismatch else ""))
    if not complete:
        record_incomplete(cfg, seq, cname, i, rd, dict(reason=end_reason, exit_code=code, frames_done=done,
                                                       frames_expected=frames, trajectory_rows=ts["rows"], wall_s=round(wall, 1)))
    if not mock:
        time.sleep(float(ex.get("sleep_between_runs_s", 5)))
    return {"seq": seq, "cell": cname, "run": i, "status": status, "attempt": attempt}


# ----------------------------------------------------------------------------- main
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", required=True)
    ap.add_argument("--dry-run", action="store_true", help="print the plan, run nothing")
    ap.add_argument("--mock", action="store_true", help="use tools/mock_oa_slam.py instead of the real executable")
    ap.add_argument("--only-cells", default=None, help="comma-separated cell names")
    ap.add_argument("--only-seqs", default=None, help="comma-separated sequence names")
    ap.add_argument("--runs", type=int, default=None, help="override ablation.runs_per_cell")
    a = ap.parse_args()
    cfg = load_config(a.config)
    plan, C = build_plan(cfg, a.only_cells.split(",") if a.only_cells else None,
                         a.only_seqs.split(",") if a.only_seqs else None, a.runs)
    rr = results_root(cfg)
    log("plan: %d runs over %d cells x %d sequences; results -> %s" % (len(plan), len(C), len({p[0] for p in plan}), rr))
    if not a.dry_run and not a.mock:
        # an oa-slam left over from a killed runner would run in parallel with the new runs
        exe = resolve_in_root(cfg, cfg["project"].get("executable"))
        others = subprocess.run(["pgrep", "-f", str(exe)], capture_output=True, text=True).stdout.split()
        if others:
            log("ABORT: %s is already running (pid %s). Stop it first; two runs at once change the results." % (exe, ", ".join(others)))
            return 4
    if not a.dry_run:
        pi = rr / "platform.json"
        if not pi.exists():
            write_json(pi, platform_info())
        shutil.copy(cfg["_config_path"], rr / "config_used.yaml")
    ex = cfg["execution"]
    max_att = int(ex.get("max_attempts_per_slot", 5))
    max_slots = max(int(ex.get("max_retried_slots_min", 2)), math.ceil(float(ex.get("max_retried_slots_rel", 0.10)) * len(plan)))
    results, stop = [], None
    for (s, c, i) in plan:
        while True:
            r = execute(cfg, s, c, C[c], i, a.mock, a.dry_run)
            if a.dry_run or r["status"] != "incomplete":
                break
            counts = incomplete_counts(cfg)
            n_slots = sum(1 for k in counts if k in set(plan))
            if counts.get((s, c, i), 0) >= max_att:
                stop = "slot %s/%s/run%02d still incomplete after %d attempts" % (s, c, i, counts[(s, c, i)])
            elif n_slots > max_slots:
                stop = "%d slots needed a repeat (limit max(%s, %s x %d) = %d)" % (
                    n_slots, ex.get("max_retried_slots_min", 2), ex.get("max_retried_slots_rel", 0.10), len(plan), max_slots)
            if stop:
                break
            log("RETRY %s %s run%02d (same slot, until complete)" % (s, c, i))
        results.append(r)
        if stop:
            log("STOP: %s. Not continuing: repeated failures usually mean a technical problem "
                "(see INCOMPLETE_ATTEMPTS.tsv and _incomplete/); report it before resuming." % stop)
            break
    summary = {}
    for r in results:
        summary[r["status"]] = summary.get(r["status"], 0) + 1
    counts = incomplete_counts(cfg) if not a.dry_run else {}
    summary["incomplete_attempts"] = sum(counts.values())
    summary["slots_repeated"] = len(counts)
    log("summary: " + ", ".join("%s=%d" % (k, v) for k, v in summary.items()))
    write_json(rr / "runner_summary.json", {"plan_size": len(plan), "results": results, "summary": summary, "stopped": stop,
                                            "finished": time.strftime("%Y-%m-%d %H:%M:%S")})
    return 3 if stop else 0


if __name__ == "__main__":
    sys.exit(main())
