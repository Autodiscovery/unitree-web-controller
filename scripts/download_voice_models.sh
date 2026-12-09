#!/usr/bin/env bash
set -euo pipefail

# Download offline Silero VAD + sherpa-onnx streaming English ASR model (~42 MB int8)
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODEL_DIR="$SCRIPT_DIR/../models/voice"
mkdir -p "$MODEL_DIR"
cd "$MODEL_DIR"

if [[ ! -f silero_vad.onnx ]]; then
    echo "Downloading silero_vad.onnx..."
    curl -fL -o silero_vad.onnx \
        https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/silero_vad.onnx
fi

ASR_NAME="sherpa-onnx-streaming-zipformer-en-20M-2023-02-17"
if [[ ! -d "$ASR_NAME" ]]; then
    echo "Downloading $ASR_NAME..."
    curl -fL "https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/${ASR_NAME}.tar.bz2" | tar xj
fi

echo "Offline voice models ready in $MODEL_DIR"
