# TensorRT precision comparison (FP32 / FP16 / INT8)

Everything here runs **on the Jetson** (TensorRT 8.5.2.2, JetPack 5.1.3), from the repo root
`/home/itmcs/khansa/oa-slam-yolov8n-seg`. The laptop has no CUDA/TensorRT: only the ONNX
(CPU) path of `bench_detector` can run there.

Open decisions (to fix before running, and to write down in the thesis):
- input size of the comparison (320 or 640): it is the size of the ONNX used below;
- calibration image folder: same domain as TUM/Bonn, **no overlap** with the evaluation sequences;
- validation set for mAP (e.g. a fixed random subset of COCO val2017).

## 0. Check the Python side

```bash
python3 -c "import tensorrt; print(tensorrt.__version__)"
python3 -c "import pycuda.driver" || python3 -c "from cuda import cudart"   # one of the two
python3 -c "import pycocotools"                                             # for the mAP
nvpmodel -q    # write the power mode down (MAXN so far); jetson_clocks is not available
```

## 1. Engines

```bash
ONNX=yolov8n-seg-640.onnx      # one ONNX for all precisions
python3 tools/trt/calibrate_int8.py --onnx $ONNX --images <calib_folder> --num 500 \
    --forbid-config oa3-agent/oa3_repeat5_gpu_fp16.yaml \
    --cache yolov8n-seg-640-int8.cache
tools/trt/build_engines.sh $ONNX yolov8n-seg-640-int8.cache
```
- The images used for calibration are listed in `yolov8n-seg-640-int8.cache.images.txt`.
- `build_engines.sh` writes `yolov8n-seg-640-{fp32,fp16,int8}.engine`, the trtexec logs and
  `BUILD_COMMANDS.md` into `oa3-agent/engine_build/`. The INT8 engine is built with `--fp16`
  as fallback for layers without INT8 kernels (say so in the report).
- Keep `fp32`/`fp16`/`int8` in the engine names: `oa-slam` and `bench_detector` read the
  precision from the name (`EFFECTIVE DETECTOR=... PRECISION=...` line).

## 2. Latency (no SLAM)

Start `tegrastats` (needs sudo) during the measurements, then for each precision:
```bash
bin/bench_detector yolov8n-seg-640-fp32.engine <images> --input-size 640 --out bench_detector.csv
```
Defaults: 50 warm-up and 500 measured iterations on at most 100 images decoded once.
`gpu_mem_MB` is the increase of the device memory in use (`cudaMemGetInfo`); on the Jetson the
GPU shares the system memory, so other processes can disturb it.

## 3. Accuracy

```bash
python3 tools/trt/eval_map.py list --ann instances_val2017.json --images val2017/ --out val_list.txt --max 500
bin/bench_detector yolov8n-seg-640-int8.engine val_list.txt --dump int8.jsonl
python3 tools/trt/eval_map.py eval --ann instances_val2017.json --dump int8.jsonl --out int8_map.json
```
The detections are the C++ ones (score ≥ 0.5, NMS 0.45), so the mAP is lower than the
ultralytics value; it is meant for comparing precisions. Also look at a few INT8 masks
next to the FP32 ones (mask edges).

## 4. SLAM accuracy and summary

Run one oa3 campaign per engine (the engine path is `det_json` in the campaign config), with
`DynamicFiltering.Enable: 1`. Export the median ATE per sequence and precision to a CSV
(`precision,sequence,ate_rmse_median`), then:
```bash
python3 tools/trt/quant_summary.py --bench bench_detector.csv \
    --map fp32=fp32_map.json --map fp16=fp16_map.json --map int8=int8_map.json \
    --ate ate.csv --out-dir results/quant
```
