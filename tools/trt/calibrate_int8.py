#!/usr/bin/env python3
"""INT8 calibration for YOLOv8n-seg with TensorRT 8.5 (run on the Jetson).

trtexec in TensorRT 8.5 can only *read* a calibration cache, so this script
produces it with an IInt8EntropyCalibrator2, and can also save the INT8 engine
directly (FP16 kept as fallback for layers without an INT8 implementation).

Preprocessing is identical to TRTDetector::detect / ObjectDetector::detect
(cv::dnn::blobFromImage(img, 1/255, (W, H), swapRB=true, crop=false)):
plain resize to the network input (no letterbox), BGR -> RGB, /255, NCHW float32.

Calibration images must come from the same domain as the evaluation data but must
NOT overlap with the evaluation sequences: pass the oa3 campaign config with
--forbid-config and the script refuses any image inside one of its seq_dir.

Example (on the Jetson):
  python3 tools/trt/calibrate_int8.py --onnx yolov8n-seg-640.onnx \
      --images /path/to/calib_images --num 500 \
      --forbid-config oa3-agent/oa3_repeat5_gpu_fp16.yaml \
      --cache yolov8n-seg-640-int8.cache --engine yolov8n-seg-640-int8.engine
"""

import argparse
import hashlib
import json
import os
import random
import re
import sys

import numpy as np

try:
    import cv2
except ImportError:
    sys.exit("OpenCV for Python (cv2) is required")


IMAGE_EXTS = (".png", ".jpg", ".jpeg")


def list_images(source):
    """Images of a folder (recursive) or of a text file with one path per line."""
    if os.path.isdir(source):
        files = []
        for root, _, names in os.walk(source):
            files += [os.path.join(root, n) for n in names if n.lower().endswith(IMAGE_EXTS)]
        return sorted(files)
    with open(source) as f:
        return [l.strip() for l in f if l.strip() and not l.startswith("#")]


def forbidden_dirs(config_path):
    """seq_dir entries of an oa3 campaign config (simple regex, no YAML dependency)."""
    dirs = []
    with open(config_path) as f:
        for line in f:
            m = re.match(r"\s*seq_dir:\s*(\S+)", line)
            if m:
                dirs.append(os.path.realpath(m.group(1).strip("'\"")))
    if not dirs:
        sys.exit("no seq_dir found in %s: is it an oa3 campaign config?" % config_path)
    return dirs


def file_sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def check_cache_meta(cache_path, meta):
    """A cache is reused only if it was made from the same ONNX and input size."""
    if not os.path.exists(cache_path):
        return
    meta_path = cache_path + ".meta.json"
    if not os.path.exists(meta_path):
        sys.exit("%s exists but has no %s: delete it or use another --cache" % (cache_path, meta_path))
    with open(meta_path) as f:
        old = json.load(f)
    if old.get("onnx_sha256") != meta["onnx_sha256"] or old.get("input") != meta["input"]:
        sys.exit("%s was made for another ONNX/input size (%s): delete it or use another --cache"
                 % (cache_path, old))


def preprocess(path, width, height):
    """Same as cv::dnn::blobFromImage(img, 1/255, Size(W, H), Scalar(), swapRB=true, crop=false)."""
    img = cv2.imread(path, cv2.IMREAD_COLOR)
    if img is None:
        raise IOError("cannot read " + path)
    img = cv2.resize(img, (width, height), interpolation=cv2.INTER_LINEAR)
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    return np.ascontiguousarray(img.transpose(2, 0, 1)[None])  # 1x3xHxW


class DeviceBuffer:
    """Minimal device allocation with pycuda, or cuda-python as a fallback."""

    def __init__(self, nbytes):
        self.nbytes = nbytes
        try:
            import pycuda.autoinit  # noqa: F401
            import pycuda.driver as cuda
            self._cuda = cuda
            self._mem = cuda.mem_alloc(nbytes)
            self.ptr = int(self._mem)
            self._kind = "pycuda"
        except ImportError:
            try:
                from cuda import cudart
            except ImportError:
                sys.exit("Neither pycuda nor cuda-python is installed: "
                         "pip3 install pycuda (or cuda-python) on the Jetson")
            self._cudart = cudart
            err, ptr = cudart.cudaMalloc(nbytes)
            if err != cudart.cudaError_t.cudaSuccess:
                sys.exit("cudaMalloc failed: %s" % err)
            self.ptr = int(ptr)
            self._kind = "cuda-python"

    def upload(self, array):
        if self._kind == "pycuda":
            self._cuda.memcpy_htod(self._mem, array)
        else:
            self._cudart.cudaMemcpy(self.ptr, array.ctypes.data, array.nbytes,
                                    self._cudart.cudaMemcpyKind.cudaMemcpyHostToDevice)


def make_calibrator(trt, images, width, height, cache_path, meta):
    class EntropyCalibrator(trt.IInt8EntropyCalibrator2):
        def __init__(self):
            trt.IInt8EntropyCalibrator2.__init__(self)
            self.images = images
            self.index = 0
            self.buffer = DeviceBuffer(3 * width * height * 4)

        def get_batch_size(self):
            return 1

        def get_batch(self, names):
            if self.index >= len(self.images):
                return None
            path = self.images[self.index]
            self.index += 1
            if self.index % 50 == 0:
                print("  calibration image %d / %d" % (self.index, len(self.images)))
            self.buffer.upload(preprocess(path, width, height))
            return [self.buffer.ptr]

        def read_calibration_cache(self):
            if os.path.exists(cache_path):
                print("Reusing existing calibration cache " + cache_path)
                with open(cache_path, "rb") as f:
                    return f.read()
            return None

        def write_calibration_cache(self, cache):
            with open(cache_path, "wb") as f:
                f.write(cache)
            with open(cache_path + ".meta.json", "w") as f:
                json.dump(meta, f, indent=2)
            print("Wrote calibration cache " + cache_path)

    return EntropyCalibrator()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--onnx", required=True, help="the ONNX used for all precisions")
    ap.add_argument("--images", required=True, help="calibration image folder or list file")
    ap.add_argument("--num", type=int, default=500, help="number of calibration images (default 500)")
    ap.add_argument("--seed", type=int, default=0, help="seed of the random image selection")
    ap.add_argument("--cache", required=True, help="calibration cache to write (or reuse if it exists)")
    ap.add_argument("--engine", help="also build and save the INT8 engine here")
    ap.add_argument("--no-fp16-fallback", action="store_true", help="do not allow FP16 for non-INT8 layers")
    ap.add_argument("--workspace-mb", type=int, default=2048)
    ap.add_argument("--forbid-config", action="append", required=True,
                    help="oa3 campaign config whose seq_dir images must not be used (required, repeatable)")
    ap.add_argument("--used-list", help="where to log the images used (default: <cache>.images.txt)")
    args = ap.parse_args()

    try:
        import tensorrt as trt
    except ImportError:
        sys.exit("TensorRT Python bindings not found (python3 -c 'import tensorrt')")

    images = list_images(args.images)
    forbidden = [d for cfg in args.forbid_config for d in forbidden_dirs(cfg)]
    overlap = [p for p in images
               if any(os.path.realpath(p).startswith(d + os.sep) for d in forbidden)]
    if overlap:
        sys.exit("%d calibration images are inside evaluation sequences, e.g. %s" % (len(overlap), overlap[0]))
    if not images:
        sys.exit("no calibration image found in " + args.images)
    random.Random(args.seed).shuffle(images)
    images = sorted(images[:args.num])

    used_list = args.used_list or args.cache + ".images.txt"
    with open(used_list, "w") as f:
        f.write("# %d calibration images, seed %d, source %s\n" % (len(images), args.seed, args.images))
        f.writelines(p + "\n" for p in images)
    print("Using %d calibration images (list: %s)" % (len(images), used_list))

    logger = trt.Logger(trt.Logger.INFO)
    builder = trt.Builder(logger)
    network = builder.create_network(1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))
    parser = trt.OnnxParser(network, logger)
    with open(args.onnx, "rb") as f:
        if not parser.parse(f.read()):
            for i in range(parser.num_errors):
                print(parser.get_error(i))
            sys.exit("failed to parse " + args.onnx)

    inp = network.get_input(0)
    _, channels, height, width = inp.shape
    print("Network input %s: %s" % (inp.name, tuple(inp.shape)))
    if channels != 3 or height <= 0 or width <= 0:
        sys.exit("expected a static 1x3xHxW input")

    meta = {"onnx": os.path.abspath(args.onnx), "onnx_sha256": file_sha256(args.onnx),
            "input": [int(channels), int(height), int(width)], "num_images": len(images),
            "seed": args.seed, "images_list": os.path.abspath(used_list)}
    check_cache_meta(args.cache, meta)

    config = builder.create_builder_config()
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, args.workspace_mb << 20)
    config.set_flag(trt.BuilderFlag.INT8)
    if not args.no_fp16_fallback:
        config.set_flag(trt.BuilderFlag.FP16)
    config.int8_calibrator = make_calibrator(trt, images, width, height, args.cache, meta)

    print("Building the INT8 engine (calibration runs first; this takes a while on the Jetson) ...")
    serialized = builder.build_serialized_network(network, config)
    if serialized is None:
        sys.exit("engine build failed")
    if args.engine:
        with open(args.engine, "wb") as f:
            f.write(serialized)
        print("Wrote engine " + args.engine)


if __name__ == "__main__":
    main()
