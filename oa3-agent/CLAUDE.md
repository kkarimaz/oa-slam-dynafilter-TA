# oa3-agent — OA-3 ablation of OA-SLAM-YOLOv8n (IJRA revision, Reviewers A & D)

Purpose: one-factor-at-a-time sensitivity analysis of the OA-SLAM object-association parameters
(P1 association IoU gates, P2 minimum observations, P3 person landmarks), N repeated runs per cell,
evaluated with evo exactly like the manuscript, reported as tables + figures for the paper.

Layout
- `oa3_config.yaml` — the campaign (paths, cells, evaluation protocol). Edit this first.
- `oa3/preflight.py` → `tools/patch_params.py` → `oa3/runner.py` → `oa3/evaluate.py` → `oa3/report.py`
- `tools/mock_oa_slam.py`, `tests/run_mock_pipeline.sh` — mock executable and end-to-end self-test.
- `.claude/skills/oa3-ablation/SKILL.md` — the operating procedure. Follow it; it has the approval gates.

Rules for any session in this folder
- Speak Indonesian to the user; keep English in code, logs and reports.
- Never change weights/confidence 0.5/ORB/camera settings; one run at a time.
- Updated 2026-10-13 (Bu Ika's instruction): detection MUST be real-time, not from a precomputed JSON.
  `det_json` in oa3_config.yaml now points at `yolov8n-seg.onnx` (live inference via `ObjectDetector`,
  src/ImageDetections.cc) for the CPU/local campaign. Same model/weights/confidence as before -- only
  the detection source changed. On the Jetson (branch `jetson`) the GPU side uses `TRTDetector`
  (src/TRTDetector.cc, TensorRT 8.5): `det_json` points at `yolov8n-seg.engine` (FP32, 320, same
  weights as the ONNX) and results go to `results_oa3_realtime_gpu`. See catatan_oa3.md section 16.
- Updated 2026-10-20: the FP32/320 Jetson campaigns (sections 16-17) are superseded. Use
  `oa3_config_fp16.yaml` (ablation) and `oa3_repeat5_gpu_fp16.yaml` (5x repeated run):
  `yolov8n-seg-640-fp16.engine`, camera YAML per sequence (fr1 TUM1, fr2 TUM2, fr3 TUM3, Bonn bonn.yaml),
  LOST frames written as identity, incomplete-run repeat protocol, per-run tegrastats, `oa3.stats`.
  No greedy selection: all 9 cells are fixed. See catatan_oa3.md section 18.
- Ask before patching/rebuilding the fork, deleting results, or launching the full matrix.
- Numbers only from the scripts' outputs. If something cannot be verified, say so.
- Python ≥ 3.8; run modules from this folder: `python -m oa3.<module> --config oa3_config.yaml`.
