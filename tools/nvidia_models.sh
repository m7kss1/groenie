#!/usr/bin/env bash
# The model revisions are immutable. Never execute model repository code.
set -euo pipefail
root=${GROENIE_MODELS:-build/nvidia}
mkdir -p "$root"
fetch() {
    local path="$root/$1" url="https://huggingface.co/$2" sha="${3:-}"
    mkdir -p "$(dirname "$path")"
    if [[ -f "$path" ]] && [[ -z "$sha" || "$(sha256sum "$path" | cut -d' ' -f1)" == "$sha" ]]; then
        return
    fi
    curl -fsSL --retry 3 "$url" -o "$path.part"
    if [[ -n "$sha" ]]; then
        echo "$sha  $path.part" | sha256sum --check
    fi
    mv "$path.part" "$path"
}
if [[ ${1:-all} != cosmos ]]; then
    fetch bolt.gguf nvidia/NVIDIA-Nemotron-3.5-Bolt-E2B-2GB/resolve/2d9e14bfc11f514814d65fd3c1f7126ded6cc524/Nemotron-3.5-Bolt-E2B-Q4_K_M.gguf ca72b685d193c997f7a118aa00d95bf82b6ca69de7b91e540b4b602ac570c014
fi
if [[ ${1:-all} != bolt ]]; then
    repo=nvidia/Cosmos3-Edge/resolve/09e9b1216e26fbd0e7e3e8472b0b5e5953335c81
    for name in config.json chat_template.jinja generation_config.json model.safetensors.index.json preprocessor_config.json processor_config.json special_tokens_map.json tokenizer.json tokenizer_config.json video_preprocessor_config.json; do
        fetch "cosmos/$name" "$repo/$name"
    done
    fetch cosmos/vision_encoder/model.safetensors "$repo/vision_encoder/model.safetensors" 2180ad739ecc96b5c1e9386892d3c5c08bfa42b9cdab9aabc53b028671db89b3
    for i in 1 2; do
        name="transformer/diffusion_pytorch_model-0000$i-of-00002.safetensors"
        sha=116134e5492c514df79a2f07214e577c397aa961387dbe1c5dda488e7994ff6b
        if [[ $i == 2 ]]; then
            sha=3b4c0aafe2705c900ac7bc743085a8e9e09c906624331bc2baa21e172e5d48e4
        fi
        fetch "cosmos/$name" "$repo/$name" "$sha"
    done
fi
