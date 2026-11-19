#!/usr/bin/env bash
set -euo pipefail

# Exports YOLO11n to a Core ML model with built-in NMS and compiles it into
# CarCopilotKit/Models/CopilotDetector.mlmodelc so Vision/CoreML runs on the iPhone 14 Pro Neural Engine.

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="$ROOT_DIR/CarCopilotKit/Models"
mkdir -p "$OUT_DIR"

if [ -d "$OUT_DIR/CopilotDetector.mlmodelc" ]; then
  echo "CopilotDetector.mlmodelc already exists, skipping export."
  exit 0
fi

WORKDIR="$(mktemp -d)"
trap 'rm -rf "$WORKDIR"' EXIT
cd "$WORKDIR"

python3 -m venv venv
./venv/bin/pip install --upgrade pip -q
./venv/bin/pip install "numpy<2.0" "ultralytics>=8.3.0" "coremltools>=8.0" -q

./venv/bin/python - <<'PY'
import numpy as np
import coremltools.converters.mil.frontend.torch.ops as torch_ops
from coremltools.converters.mil.mil import Builder as mb
from coremltools.converters.mil.frontend.torch.ops import _get_inputs

# Guard against 1-element 1D tensor/ndarray scalar cast in newer PyTorch/NumPy combinations
def _safe_cast(context, node, dtype, dtype_str):
    inputs = _get_inputs(context, node, expected=1)
    x = inputs[0]
    if not (len(x.shape) == 0 or np.all([d == 1 for d in x.shape])):
        raise ValueError("input to cast must be either a scalar or a 1D tensor with 1 element")
    if x.can_be_folded_to_const():
        val = x.val.item() if hasattr(x.val, "item") else x.val
        res = mb.const(val=dtype(val), name=node.name)
    elif len(x.shape) > 0:
        x = mb.squeeze(x=x, name=node.name + "_squeeze")
        res = mb.cast(x=x, dtype=dtype_str, name=node.name)
    else:
        res = mb.cast(x=x, dtype=dtype_str, name=node.name)
    context.add(res, node.name)

torch_ops._cast = _safe_cast

from ultralytics import YOLO
model = YOLO("yolo11n.pt")
model.export(format="coreml", nms=True, imgsz=640)
PY

PKG_PATH="$(find "$WORKDIR" -maxdepth 2 \( -name "yolo11n.mlpackage" -o -name "yolo11n.mlmodel" \) | head -n 1)"
if [ -z "$PKG_PATH" ]; then
  echo "ERROR: Core ML export did not produce yolo11n.mlpackage" >&2
  exit 1
fi

xcrun coremlcompiler compile "$PKG_PATH" "$OUT_DIR"
COMPILED_DIR="$(find "$OUT_DIR" -maxdepth 1 -name "yolo11n.mlmodelc" | head -n 1)"
if [ -n "$COMPILED_DIR" ] && [ "$COMPILED_DIR" != "$OUT_DIR/CopilotDetector.mlmodelc" ]; then
  rm -rf "$OUT_DIR/CopilotDetector.mlmodelc"
  mv "$COMPILED_DIR" "$OUT_DIR/CopilotDetector.mlmodelc"
fi

echo "Compiled Core ML model at: $OUT_DIR/CopilotDetector.mlmodelc"
