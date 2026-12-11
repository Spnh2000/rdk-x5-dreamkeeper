#!/bin/bash
# Convert a trained YOLOv8-seg sorter model (.pt) into a BPU model for the RDK X5.
#
#   scripts/convert_sorter.sh <weights.pt> <calibration image dir> <work dir> <rdk_model_zoo conversion dir>
#
# Steps (details in docs/stage3/sorter-v1-model.md):
#   1. export_monkey_patch.py (D-Robotics rdk_model_zoo): ONNX with NHWC outputs per stride
#   2. pad_cls_onnx.py: pad the class heads to a multiple of 8 channels (BPU alignment)
#   3. mapper.py in the OpenExplorer Docker image: INT8 calibration and compilation
#   4. hb_model_modifier -a Dequantize: remove the CPU dequantize nodes (done in the decode)
# Calibration images: 640x640, letterboxed (centred, black border), like the camera input.
# Result: <work dir>/out/<name>_pad8_bayese_640x640_nv12_modified.bin
set -euo pipefail
PT=$(realpath "$1"); CAL=$(realpath "$2"); W=$(realpath -m "$3"); ZOO=$(realpath "$4")
NAME=$(basename "$PT" .pt)
PY=${PYTHON:-python3}
IMAGE=openexplorer/ai_toolchain_ubuntu_20_x5_cpu:v1.2.8
HERE=$(dirname "$(realpath "$0")")

mkdir -p "$W/cal"
[ "$PT" -ef "$W/$NAME.pt" ] || cp "$PT" "$W/$NAME.pt"
[ "$CAL" -ef "$W/cal" ] || cp "$CAL"/*.jpg "$W/cal/"
N=$(ls "$W/cal" | wc -l)
cd "$W"
$PY "$ZOO/export_monkey_patch.py" --pt "$NAME.pt"
$PY "$HERE/pad_cls_onnx.py" "$NAME.onnx" "${NAME}_pad8.onnx"
docker run --rm --shm-size=8g -v "$W":/work -v "$ZOO":/conv:ro --workdir /work $IMAGE bash -c "\
  python3 /conv/mapper.py --onnx /work/${NAME}_pad8.onnx --cal-images /work/cal --output-dir /work/out \
    --cal-sample-num $N --jobs 8 --ws /work/.ws && \
  cd /work/out && hb_model_modifier ${NAME}_pad8_bayese_640x640_nv12.bin -a Dequantize > /dev/null 2>&1; \
  chown -R $(id -u):$(id -g) /work"
ls -l "$W/out/${NAME}_pad8_bayese_640x640_nv12_modified.bin"
