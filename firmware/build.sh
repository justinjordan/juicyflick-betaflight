#!/bin/bash
# Build Betaflight for the browser (WASM target).
#
# Copies the WASM platform files (firmware/wasm-target) into the pristine
# Betaflight checkout (third_party/betaflight), builds with Emscripten and puts
# the result in firmware/dist. Betaflight's own source files are not changed.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
BF="$ROOT/third_party/betaflight"
OVERLAY="$HERE/wasm-target"
DIST="$HERE/dist"

# shellcheck disable=SC1091
source "$ROOT/third_party/emsdk/emsdk_env.sh" >/dev/null 2>&1

# Overlay files are all new files; refuse to replace a Betaflight file
(cd "$OVERLAY" && find . -type f) | while read -r f; do
    dest="$BF/$f"
    if [ -e "$dest" ] && ! [ -e "$dest.wasm-overlay" ] && ! cmp -s "$OVERLAY/$f" "$dest"; then
        if ! grep -q "WASM" "$dest" 2>/dev/null; then
            echo "refusing to overwrite Betaflight file: $f" >&2
            exit 1
        fi
    fi
    mkdir -p "$(dirname "$dest")"
    cp "$OVERLAY/$f" "$dest"
done

cd "$BF"
make TARGET=WASM -j8 "$@"

mkdir -p "$DIST"
ELF="$(ls -t obj/main/betaflight_WASM.elf 2>/dev/null | head -1 || true)"
if [ -z "$ELF" ]; then
    ELF="$(ls -t obj/main/*WASM*.elf obj/*WASM* 2>/dev/null | head -1)"
fi
cp "$ELF" "$DIST/betaflight.mjs"
cp "${ELF%.elf}.wasm" "$DIST/betaflight.wasm" 2>/dev/null || cp "$(dirname "$ELF")"/*.wasm "$DIST/betaflight.wasm"
echo "built: $DIST/betaflight.mjs + betaflight.wasm"
