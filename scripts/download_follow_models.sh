#!/usr/bin/env bash
set -euo pipefail

# Download lightweight offline ONNX person detector (YOLOv8n, ~12 MB) for Follow Me mode
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODEL_DIR="$SCRIPT_DIR/../models/vision"
mkdir -p "$MODEL_DIR"
cd "$MODEL_DIR"

if [[ ! -f yolov8n.onnx ]]; then
    echo "Downloading yolov8n.onnx..."
    curl -fL --retry 3 -o yolov8n.onnx.tmp \
        "https://github.com/yoobright/yolo-onnx/raw/master/yolov8n.onnx"
    mv yolov8n.onnx.tmp yolov8n.onnx
fi

ls -lh "$MODEL_DIR/yolov8n.onnx"
echo "Offline Follow Me vision model ready in $MODEL_DIR"
