# OA-SLAM + Dynamic Object Filtering (Khansa's undergraduate thesis)

## What this repo is
Fork of OA-SLAM (Zins, Simon, Berger, ISMAR 2022), which is built on ORB-SLAM2.
Changes already made vs upstream OA-SLAM:
- Object detector swapped from YOLOv5 to YOLOv8n-seg.
- TensorRT detector (`TRTDetector`) for `.engine` models on the Jetson (branch `jetson`).
- Per-frame tracking state output and LOST frames written as identity (branch `jetson`, `Examples/oa-slam.cc`).
- Dynamic object filtering behind `DynamicFiltering.*` in `Cameras/{TUM1,TUM2,TUM3,bonn}.yaml` (default `Enable: 0` = original behaviour). Code: `DynamicObjects.h/.cc`, `Tracking`, `ORBextractor`.
- Quantization tools: `bin/bench_detector` (`tools/bench_detector.cc`) and `tools/trt/` (steps in `tools/trt/README.md`).
  Plan: `Doc/PLAN_DYNAMIC_FILTERING.md`. Report, test status and open TODOs: `Doc/CHANGES_DYNAMIC_FILTERING.md`.

The system runs **monocular** (RGB only, no depth). Absolute scale is not observable.

Current work: dynamic object filtering + TensorRT quantization comparison (FP32 / FP16 / INT8). Work branch: `jetson`.
The detailed task description comes from a handover document that will be added to `Doc/` (not there yet).
`Doc/DYNAMIC_FILTERING_PORTING.md` (previous implementation in another repo) does NOT exist in this repo yet.
When either arrives, treat it as a reference, not as ground truth: verify every file/function it names against this repo.

## Environment
Claude Code is used on two machines. Run `uname -m` first to know which one this is:
- `aarch64` = the Jetson. Build, smoke-run, build engines and benchmark directly here. The machine is shared: before building or measuring, check that no oa3 campaign or other heavy job is running (`pgrep -af "oa-slam|oa3\.|trtexec"`). Never rebuild during a campaign. No sudo: ask Khansa for anything that needs it (e.g. `tegrastats`).
- `x86_64` = the laptop. No CUDA / TensorRT: engines cannot be built or run. Prepare scripts and tell Khansa what to run on the Jetson.

Fields marked UNKNOWN about the Jetson: when running there, find the value by inspection and propose the update to Khansa.

- Target device: NVIDIA Jetson AGX Xavier, L4T R35.5 / JetPack 5.1.3, aarch64, CUDA 11.4, cuDNN 8.6, TensorRT 8.5.2.2, OpenCV 4.10 (CUDA build in `/usr/local`), Python 3.8.10. Source: `oa3-agent/catatan_oa3.md` §16. Power mode MAXN; `jetson_clocks` is NOT enabled (needs sudo, machine is shared).
  Eigen / Pangolin versions on the Jetson: UNKNOWN.
- Jetson repo path: `/home/itmcs/khansa/oa-slam-yolov8n-seg`.
- Laptop: Ubuntu 20.04.6, x86_64, AMD GPU, no CUDA / TensorRT.
- Laptop libraries: OpenCV 4.8.0 built locally in `~/opt/opencv-4.8.0` (picked up via `CMAKE_PREFIX_PATH` in `~/.bashrc`; the apt OpenCV 4.2.0 is too old for the YOLOv8 head), Eigen 3.3.7, Pangolin 0.9.5.
- How YOLOv8n-seg is run, chosen by the extension of the 4th CLI argument (`Examples/oa-slam.cc`):
  - `.onnx` → OpenCV DNN on CPU, class `ObjectDetector` in `src/ImageDetections.cc` (`readNetFromONNX`, `DNN_BACKEND_OPENCV`). Needs `USE_DNN` (OpenCV 4).
  - `.engine` → TensorRT, class `TRTDetector` in `src/TRTDetector.cc`. Compiled only when `nvinfer` is found (`USE_TENSORRT`, `CMakeLists.txt`).
  - `.json` → precomputed detections (`DetectionsFromFile`). Not allowed for the current experiments: detection must be real-time.
  - Engines in use: `yolov8n-seg-640-fp16.engine` (current, `trtexec --fp16`, log in `oa3-agent/engine_build/`), `yolov8n-seg.engine` (FP32, 320, superseded). Model files are gitignored (`*.onnx`, `*.pt`, `*.engine`); on the laptop the ONNX is at `~/Documents/coding/oa-slam-yolov8n-seg/yolov8n-seg.onnx`.
- Python env (laptop): no venv/conda, system Python 3.8.10 with user packages in `~/.local`: ultralytics 8.4.96, onnx 1.14.1, onnxruntime 1.17.0, evo 1.31.1. Python packages on the Jetson: UNKNOWN.

## Build & run
- Build: `./build.sh` (DBoW2, g2o, Osmap, unpacks the vocabulary, then CMake). Produces `bin/oa-slam`, `bin/oa-slam_localization` and `bin/bench_detector`. When the third-party libraries are already built: `cd build && cmake .. && make -j4`. Note: it sources `/opt/intel/openvino/setupvars.sh`, which does not exist on the laptop; the script continues anyway.
- Run (monocular, 7 arguments), from the folder where outputs should go:
  `OASLAM_HEADLESS=1 <repo>/bin/oa-slam <repo>/Vocabulary/ORBvoc.txt <repo>/Cameras/TUM3.yaml <seq_dir>/rgb.txt <model.onnx|model.engine> <ignore_file|null> points+objects <out_name>`
  - `out_name` must be a short name without a path, otherwise outputs are silently not saved (`scripts/manual_run_commands.md`).
  - Camera YAML per sequence: fr1 → `TUM1.yaml`, fr2 → `TUM2.yaml`, fr3 → `TUM3.yaml`, Bonn → `bonn.yaml`.
  - `OASLAM_HEADLESS=1` disables the viewer windows (used for benchmarking).
  - Outputs: `camera_poses_<out_name>_tum.txt` (trajectory, TUM format), `frame_states_<out_name>.csv`, `keyframes_poses_<out_name>.json`, `map_points_<out_name>.obj`, `map_objects_<out_name>.obj`, `dynamic_frame_stats.csv` and `dynamic_detections.csv` (dynamic filtering logs).
- Evaluation harness: `oa3-agent/` (preflight → runner → evaluate → report, 5x repeats, LOST handling). Run from that folder: `python3 -m oa3.<module> --config <config>.yaml`. Current Jetson config: `oa3_repeat5_gpu_fp16.yaml`. See `oa3-agent/README.md` and `oa3-agent/CLAUDE.md`.
- Trajectory eval protocol (same as the manuscript, `oa3-agent/catatan_oa3.md` §8): ATE RMSE with SE(3) Umeyama alignment **without** scale (`evo_ape tum <gt> <est> -a`), untracked (identity) poses dropped first, RPE with delta 1 frame. Do not switch to `-as` (Sim(3)) without asking; older scripts such as `scripts/retry_failed_runs.sh` still use the old `-as` protocol.

## Data
- Evaluation sequences on the Jetson: `/home/itmcs/Riset_SLAM/Dataset/tum/rgbd_dataset_freiburg*` and `/home/itmcs/Riset_SLAM/Dataset/bonn/rgbd_bonn_*` (list in `oa3-agent/oa3_repeat5_gpu_fp16.yaml`).
- Evaluation sequences on the laptop: `/media/khansa/KINGSTON/Dataset/TUM_RGBD/` and `/media/khansa/KINGSTON/Dataset/BONN/` (external drive, mount it first). Partial copies (rgb only) in `~/Documents/coding/final_project_computer_vision/Dataset/`.
- INT8 calibration images: UNKNOWN, to be confirmed by Khansa on the Jetson. Must NOT overlap with the evaluation sequences.

## Working rules
- Plan first. Do not edit, create or delete files until Khansa has approved a written plan. If the implementation needs to deviate from the approved plan, stop and ask.
- Every new behaviour goes behind a config switch in the settings YAML (e.g. `DynamicFiltering.Enable: 0/1`) so the baseline and the modified system can be compared with the same binary.
- Do not modify `Vocabulary/` or anything under `Thirdparty/` unless the approved plan says so.
- Keep a running log of every changed / added / removed file in `Doc/CHANGES_DYNAMIC_FILTERING.md`.
- Thesis facts (claims, numbers, citations) come only from `Doc/` and from Khansa. Do not invent results or paper claims.
- Talk to Khansa in casual Bahasa Indonesia. Code, comments and commit messages in English.
