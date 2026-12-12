#!/usr/bin/env bash
# Build the FP32 / FP16 / INT8 TensorRT engines of YOLOv8n-seg from ONE ONNX (run on the Jetson).
# Only the precision differs between the engines; input size, thresholds and
# post-processing stay the same (they live in TRTDetector).
#
# Usage: tools/trt/build_engines.sh <model.onnx> <calib.cache> [out_dir] [log_dir]
#   <model.onnx>   e.g. yolov8n-seg-640.onnx (its input size is the one compared)
#   <calib.cache>  INT8 calibration cache from tools/trt/calibrate_int8.py
#                  (pass "none" to skip the INT8 engine)
#   out_dir        where the engines go (default: next to the ONNX)
#   log_dir        trtexec logs and command lines (default: oa3-agent/engine_build)
#
# Engine names carry the precision (…-fp32/-fp16/-int8.engine): oa-slam and
# bench_detector read the precision from the file name.
set -euo pipefail

if [ $# -lt 2 ]; then
  sed -n '2,15p' "$0"; exit 1
fi
ONNX=$1
CACHE=$2
OUT_DIR=${3:-$(dirname "$ONNX")}
REPO=$(cd "$(dirname "$0")/../.." && pwd)
LOG_DIR=${4:-$REPO/oa3-agent/engine_build}
TRTEXEC=${TRTEXEC:-/usr/src/tensorrt/bin/trtexec}
WORKSPACE=${WORKSPACE:-2048}

[ -x "$TRTEXEC" ] || { echo "trtexec not found at $TRTEXEC (set TRTEXEC=...)"; exit 1; }
mkdir -p "$OUT_DIR" "$LOG_DIR"
BASE=$(basename "$ONNX" .onnx)
CMDS="$LOG_DIR/BUILD_COMMANDS.md"

build() {  # build <precision> <extra trtexec flags...>
  local prec=$1; shift
  local engine="$OUT_DIR/$BASE-$prec.engine"
  local log="$LOG_DIR/trtexec_${BASE}_$prec.log"
  local cmd=("$TRTEXEC" "--onnx=$ONNX" "--saveEngine=$engine" "--workspace=$WORKSPACE" "$@")
  echo "== $prec: ${cmd[*]}"
  { echo "### $prec ($(date -Iseconds))"; echo '```'; echo "${cmd[*]}"; echo '```'; echo "log: $(basename "$log")"; echo; } >> "$CMDS"
  "${cmd[@]}" > "$log" 2>&1 || { echo "trtexec failed, see $log"; exit 1; }
  grep -E "GPU Compute Time|Throughput" "$log" | tail -2 || true
}

{ echo "## $(date -Iseconds) $(hostname)"; echo; echo "- ONNX: $ONNX ($(sha256sum "$ONNX" | cut -c1-16))";
  echo "- TensorRT: $(dpkg -l 2>/dev/null | awk '/ tensorrt /{print $3}' || true)";
  echo "- Power mode: $(nvpmodel -q 2>/dev/null | head -1 || echo unknown)"; echo; } >> "$CMDS"

build fp32
build fp16 --fp16
if [ "$CACHE" != "none" ]; then
  [ -f "$CACHE" ] || { echo "calibration cache $CACHE not found"; exit 1; }
  # --fp16 lets layers without an INT8 implementation fall back to FP16 instead of FP32.
  build int8 --int8 --fp16 "--calib=$CACHE"
fi
echo "Engines in $OUT_DIR, logs and commands in $LOG_DIR"
