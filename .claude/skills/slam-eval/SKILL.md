---
name: slam-eval
description: Run OA-SLAM (monocular) on TUM / Bonn sequences and compute ATE/RPE with evo through the existing oa3-agent harness, comparing baseline vs dynamic filtering (and optionally per TensorRT precision). Use whenever trajectory accuracy needs to be measured or compared.
---

# SLAM evaluation

Arguments (optional): `$ARGUMENTS` = sequence names and/or configs to evaluate. Default: the sequences in the current campaign config (`oa3-agent/oa3_repeat5_gpu_fp16.yaml` on the Jetson).

## Ground rules
- Use the existing harness in `oa3-agent/` (read `oa3-agent/CLAUDE.md` and `oa3-agent/README.md` first). Do not write a parallel runner or a new evaluation protocol, so the new numbers stay comparable with the manuscript and earlier campaigns.
- OA-SLAM runs monocular. Evaluation protocol = manuscript protocol (`oa3-agent/catatan_oa3.md` §8): ATE RMSE with SE(3) Umeyama alignment without scale (`evo_ape -a`, `align_scale: false`), identity (untracked) poses dropped, RPE delta 1 frame. Do not change this without Khansa's approval.
- Detection must be real-time (`.onnx` or `.engine`), never a precomputed `.json`.
- Do not change weights, confidence 0.5, ORB or camera settings between compared configs; only the variable under test may differ.
- Runs happen on the Jetson. Check the machine with `uname -m`: on the Jetson (`aarch64`) run them directly, after checking that no other campaign is running (see CLAUDE.md "Environment"); on the laptop (`x86_64`) prepare the config and the exact commands and ask Khansa to run them.
- Ask before rebuilding the fork, deleting results, or launching a full matrix.

## Procedure
1. Make sure the build is up to date (`./build.sh`, see CLAUDE.md). Stop and report if it fails.
2. Prepare one campaign config per compared variant, copied from the current one (e.g. `oa3_repeat5_gpu_fp16.yaml`), differing only in the variable under test (dynamic filtering on/off in the camera YAML, or `det_json` pointing at another precision's engine). Give each variant its own results folder; never overwrite an earlier results folder.
3. Run, from `oa3-agent/`:
   - `python3 -m oa3.preflight --config <cfg>.yaml` (all PROBLEM lines must be gone)
   - a smoke run first (`python3 -m oa3.runner --config <cfg>.yaml --only-seqs <one> --runs 1`), then the full run (5 runs per sequence)
   - `python3 -m oa3.evaluate --config <cfg>.yaml`, then `python3 -m oa3.report --config <cfg>.yaml`
4. Trajectory per run: `camera_poses_<out_name>_tum.txt`; tracking state per frame: `frame_states_<out_name>.csv`.
5. Report the change of dynamic filtering vs baseline per sequence as `(baseline - ours) / baseline * 100%` on the median ATE RMSE, together with the number of failed / repeated runs and the tracked-frame ratio.
6. Never silently drop a failed run. Report it with the harness's own counters.

## Numbers
Only from the harness outputs. If something cannot be verified, say so.
