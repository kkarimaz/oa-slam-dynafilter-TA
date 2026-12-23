---
name: trt-quant-bench
description: Build TensorRT engines for YOLOv8n-seg in FP32, FP16 and INT8 on the Jetson and benchmark latency, detection/mask accuracy and downstream SLAM accuracy. Use for anything about quantization, engine export, INT8 calibration or precision comparison.
---

# TensorRT quantization benchmark (YOLOv8n-seg)

## What already exists (verify before relying on it)
- `TRTDetector` (`include/TRTDetector.h`, `src/TRTDetector.cc`), TensorRT 8.5 API (`deserializeCudaEngine`, `enqueueV2`). Built only when `nvinfer` is found (`USE_TENSORRT`).
- The engine is chosen by the 4th CLI argument of `bin/oa-slam` (file extension `.engine`), not by a YAML key.
- Current engine: `yolov8n-seg-640-fp16.engine`, built on the Xavier with
  `trtexec --onnx=yolov8n-seg-640.onnx --saveEngine=yolov8n-seg-640-fp16.engine --fp16 --workspace=2048`
  (log: `oa3-agent/engine_build/trtexec_640_fp16.log`, details in `oa3-agent/catatan_oa3.md` §18).
  An older FP32 engine uses input 320 (superseded).
- Model files are gitignored (`*.onnx`, `*.pt`, `*.engine`).
- Tools for the steps below: `bin/bench_detector` and `tools/trt/` (`calibrate_int8.py`, `build_engines.sh`, `eval_map.py`, `quant_summary.py`). Follow `tools/trt/README.md` and do not write parallel scripts. Their TensorRT parts were written on the laptop and never compiled or run there: treat the first Jetson run as a test.

## Ground rules
- Engines are tied to the GPU, TensorRT version and JetPack: build them on the Jetson (TensorRT 8.5.2.2, JetPack 5.1.3). Check the machine with `uname -m`: on the Jetson (`aarch64`) build and benchmark directly, after checking that nothing heavy is running (see CLAUDE.md "Environment"); the laptop (`x86_64`) has no CUDA/TensorRT, so there only prepare scripts and tell Khansa exactly what to run.
- Same ONNX file, same input size, same NMS / confidence thresholds (confidence 0.5) for all precisions. Only the precision may differ. The input size for the comparison (320 or 640) is an OPEN DECISION: ask Khansa, do not pick one.
- INT8 calibration images must come from the same domain as the evaluation data but must not overlap with the evaluation sequences. Their location is not decided yet (see CLAUDE.md "Data"): ask, do not choose a folder yourself. Log which images were used.
- `jetson_clocks` cannot be enabled (needs sudo, shared machine). Do not try to set clocks; record the power mode (`nvpmodel -q`, MAXN so far) and log `tegrastats` (started by Khansa with sudo) during measurements.

## Steps
1. **ONNX**: reuse the existing ONNX for the chosen input size. If a new export is needed, record the ultralytics version, opset and export arguments.
2. **Engines** with `trtexec`, keeping full command lines and logs in `oa3-agent/engine_build/`:
   - FP32: no precision flag
   - FP16: `--fp16`
   - INT8: `--int8` with a calibration cache from an entropy calibrator (IInt8EntropyCalibrator2) over the calibration set; keep `--fp16` as fallback for layers that cannot run in INT8, and say so in the report.
3. **Runtime selection**: keep using the engine path argument unless the handover document / approved plan asks for a YAML key.
4. **Micro-benchmark** (standalone, no SLAM): warm up 50 iterations, then measure 500. Report preprocess / inference / postprocess (incl. mask decoding) separately as mean, p50, p95 in ms, plus FPS and peak GPU memory.
5. **Accuracy**: box mAP50, box mAP50-95, mask mAP50-95 on a fixed validation set (state which one). Check visually that INT8 masks are not degraded at the edges; save a few side-by-side images.
6. **Downstream SLAM**: run the `slam-eval` skill once per precision (one campaign config per engine).
7. **Output**: a CSV with
   `precision, input_size, engine_size_MB, infer_ms_mean, infer_ms_p95, e2e_ms_mean, fps, gpu_mem_MB, box_mAP50, box_mAP50_95, mask_mAP50_95, ate_rmse_median_per_sequence...`
   and a short plot script for latency-vs-accuracy and ATE-per-precision charts. Output location follows the approved plan.
