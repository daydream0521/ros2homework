#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
mkdir -p runtime
python3 -m pip install --no-cache-dir --target runtime/ort --no-deps onnxruntime==1.18.1
curl -fL --retry 2 -o runtime/yolox-nano.onnx.part \
  https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx
mv runtime/yolox-nano.onnx.part runtime/yolox-nano.onnx
