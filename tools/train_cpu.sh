#!/usr/bin/env bash
# Keep training packages out of both the lab and the model servers.
set -euo pipefail
env=build/training
uv venv --allow-existing --python 3.12 "$env"
uv export --locked --extra lab --no-dev --no-emit-project > "$env/requirements.txt"
uv pip install --python "$env/bin/python" -r "$env/requirements.txt"
uv pip install --python "$env/bin/python" --index https://download.pytorch.org/whl/cpu 'torch==2.10.0+cpu'
uv pip install --python "$env/bin/python" 'onnx==1.19.1'
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LP_NUM_THREADS=2 MUJOCO_GL=egl
case "${1:-}" in
  walking)
    for step in train_ppo train_camera train_stability; do
      "$env/bin/python" -m tools."$step" --workers "${WORKERS:-4}"
    done
    "$env/bin/python" -m tools.train_recovery
    ;;
  masks)
    "$env/bin/python" -m tools.vision_data --workers "${WORKERS:-4}"
    "$env/bin/python" -m tools.train_masks
    ;;
  *) echo "Use walking or masks" >&2; exit 2 ;;
esac
