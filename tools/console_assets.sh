#!/usr/bin/env bash
# Keep the client self-contained on loopback or a private network.
set -euo pipefail
version=0.180.0
dest="$PWD/build/office/three"
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT
curl -fsSL --retry 3 "https://registry.npmjs.org/three/-/three-$version.tgz" -o "$scratch/three.tgz"
echo "ad66d724565ee29a2467277fa84daa5ed0211d6b8d446e9ef29f6bae0cd14144  $scratch/three.tgz" | sha256sum --check --quiet
mkdir -p "$dest"
tar -xzf "$scratch/three.tgz" -C "$dest" --strip-components=1 \
  package/LICENSE package/build/three.{module,core}.min.js \
  package/examples/jsm/{controls/OrbitControls,loaders/GLTFLoader,utils/BufferGeometryUtils}.js
touch "$dest/.ready"
