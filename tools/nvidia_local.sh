#!/usr/bin/env bash
# CPU reference deployment for a Linux x86-64 lab. Both APIs stay on loopback.
set -euo pipefail
export GROENIE_MODELS=${GROENIE_MODELS:-build/nvidia}
root=$GROENIE_MODELS
runtime="$root/runtime"
version=3d80487134e57d43338150e25b7e2a477cca34cb

case "${1:-}" in
  isaac-setup)
    if [[ ! -x "$runtime/bin/python" ]] || ! "$runtime/bin/python" -c 'import numpy,torch' 2>/dev/null; then
        uv venv --allow-existing --python 3.12 "$runtime"
        uv pip install --python "$runtime/bin/python" --index https://download.pytorch.org/whl/cpu 'torch==2.10.0+cpu'
        uv pip install --python "$runtime/bin/python" 'numpy==2.5.5'
    fi
    exec "$runtime/bin/python" tools/isaac_models.py
    ;;
  train)
    exec "$runtime/bin/python" tools/train_walk.py
    ;;
  setup)
    bash tools/nvidia_models.sh
    uv venv --allow-existing --python 3.12 "$runtime"
    uv pip install --python "$runtime/bin/python" --index https://download.pytorch.org/whl/cpu \
        'torch==2.10.0+cpu' 'torchvision==0.25.0+cpu'
    uv pip install --python "$runtime/bin/python" 'transformers==5.27.1' fastapi uvicorn pillow 'numpy==2.5.5'
    bash "$0" isaac-setup
    if [[ ! -d "$root/llama/.git" ]]; then
        git init -q "$root/llama"
    fi
    git -C "$root/llama" fetch --depth 1 https://github.com/ggml-org/llama.cpp "$version"
    git -C "$root/llama" checkout --detach "$version"
    cmake -S "$root/llama" -B "$root/bin-build" -DCMAKE_BUILD_TYPE=Release \
        -DLLAMA_BUILD_UI=OFF -DLLAMA_BUILD_TESTS=OFF -DLLAMA_BUILD_EXAMPLES=OFF \
        -DLLAMA_BUILD_MTMD=OFF -DLLAMA_OPENSSL=OFF
    cmake --build "$root/bin-build" --target llama-server -j "${WORKERS:-4}"
    ;;
  planner)
    exec "${LLAMA_SERVER:-$root/bin-build/bin/llama-server}" -m "$root/bolt.gguf" \
      --alias nemotron-e2b --host 127.0.0.1 --port 18080 -ngl 0 -np 1 -c 2048 -t 5 \
      -b 128 -ub 64 --jinja --reasoning off
    ;;
  vision)
    exec "$runtime/bin/python" tools/cosmos_cpu.py
    ;;
  serve)
    if [[ " $* " == *" --scenario neural "* || " $* " == *" --scenario rover "* ]] && [[ ! -f build/isaac/velocity.npz || ! -f build/isaac/avoid.npz ]]; then
        bash "$0" isaac-setup
    fi
    bash "$0" planner &
    planner=$!
    bash "$0" vision &
    vision=$!
    lab=""
    trap 'kill "$planner" "$vision" ${lab:+"$lab"} 2>/dev/null || true' EXIT
    for port in 18080 18200; do
        for _ in {1..120}; do
            kill -0 "$planner" "$vision"
            if curl -fs "http://127.0.0.1:$port/v1/models" > /dev/null; then break; fi
            sleep 1
        done
        curl -fsS "http://127.0.0.1:$port/v1/models" > /dev/null
    done
    shift
    GROENIE_NVIDIA=1 uv run --locked --extra lab python -m groenie.lab.studio "$@" &
    lab=$!
    wait "$lab"
    ;;
  *) echo "Use isaac-setup, train, setup, planner, vision or serve" >&2; exit 2 ;;
esac
