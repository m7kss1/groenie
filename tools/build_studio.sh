#!/usr/bin/env bash
# Build the MPL-2.0 Foxglove Studio 1.86 browser client from the archived source.
set -euo pipefail
if [[ $(uname -sm) != 'Linux x86_64' ]]; then
    echo "Build Studio on Linux x86_64, then copy build/office/studio to the simulator." >&2
    exit 1
fi
dest="$PWD/build/office/studio"
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT
cd "$scratch"

fetch() {
    curl --retry 3 -fsSL "$1" -o "$2"
    echo "$3  $2" | sha256sum --check --quiet
}

revision=a65add813d0c1271a21a023a08fd66252dc9a054
fetch "https://codeload.github.com/min-zou/foxglove/tar.gz/$revision" src.tar.gz \
    77f14afdca93baaf10858d31a832c524667399640684bf15a80dcfbbb9678e6d
tar -xzf src.tar.gz --strip-components=1
fetch https://registry.npmjs.org/node-linux-x64/-/node-linux-x64-20.19.5.tgz node.tgz \
    82efe0319dc8cbea8450d100cdfb7f61fe16ade12d222d7e4b17b1d07ec90052
tar -xzf node.tgz package/bin/node
fetch https://registry.npmjs.org/npm/-/npm-10.8.2.tgz npm.tgz \
    c8c61ba0fa0ab3b5120efd5ba97fdaf0e0b495eef647a97c4413919eda0a878b
mkdir npm
tar -xzf npm.tgz -C npm --strip-components=1
ln -s "$scratch/npm/bin/npm-cli.js" package/bin/npm
fetch https://repo.yarnpkg.com/3.6.3/packages/yarnpkg-cli/bin/yarn.js yarn.cjs \
    08ead1821a257416e6f217e89365425bf4b6d2430c3279318bedcec1a245fff5
# Old Yarn passes the Git config option as a single argument. Git 2.53 rejects it.
sed -i 's/"-c core.autocrlf=false"/"-c","core.autocrlf=false"/g' yarn.cjs
# Skip development-only Yarn plugins and the repository's Corepack wrapper.
sed -i '/^plugins:/,$d' .yarnrc.yml
# Comlink is built from a pinned Git commit. Pin its repacked Node 20 artifact.
sed -i 's/1d89d5dee814e71f1cf5d46b5d4b8223bbc598d5b9a82ed53791b4127d35a3473d9cb1a4984e1d034ac6322de0a4dfb72d131529f870604efe79b42f4462dc98/5e1d3e35fcf074e19eb55926386e37128621ab8395a8052e9b59b95d7272b6c880227ab7bd59c6465500e8a7216851bdf4232191c78bd294ef95ec3bc3406613/' yarn.lock
# Restore fonts, icons and panel thumbnails from their Git LFS pointers.
while read -r path; do
    sha=$(sed -n 's/^oid sha256://p' "$path")
    fetch "https://media.githubusercontent.com/media/min-zou/foxglove/$revision/$path" "$path" "$sha"
done < <(grep -rl '^version https://git-lfs' packages | grep -v '\.bag$')

export PATH="$scratch/package/bin:$PATH" YARN_IGNORE_PATH=1 YARN_ENABLE_MIRROR=0
export YARN_NPM_REGISTRY_SERVER=https://registry.npmjs.org NODE_OPTIONS=--max_old_space_size=10000
export ELECTRON_SKIP_BINARY_DOWNLOAD=1 PUPPETEER_SKIP_DOWNLOAD=1 PLAYWRIGHT_SKIP_BROWSER_DOWNLOAD=1
node yarn.cjs install --immutable > install.log 2>&1 || { tail -30 install.log; exit 1; }
# Leave more space for the two 3D views on first launch. The sidebar is still toggleable.
workspace=packages/studio-base/src/providers/WorkspaceContextProvider.tsx
sed -i '/item: "panel-settings"/,+1s/open: true/open: false/' "$workspace"
node yarn.cjs run web:build:prod > build.log 2>&1 || { tail -40 build.log; exit 1; }
grep -q FOXGLOVE_STUDIO_DEFAULT_LAYOUT_PLACEHOLDER web/.webpack/index.html
mkdir -p "$dest"
cp -R web/.webpack/. "$dest/"
cp LICENSE "$workspace" "$dest/"
echo "Foxglove Studio 1.86 (MPL-2.0) https://github.com/min-zou/foxglove/tree/$revision" > "$dest/SOURCE.txt"
echo "Local change: the panel settings sidebar starts closed. See WorkspaceContextProvider.tsx." >> "$dest/SOURCE.txt"
echo "Built Foxglove Studio in $dest"
