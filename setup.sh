#!/bin/bash
# Fetch the third-party sources this sim builds from, at the versions it was
# built and tested with, into third_party/ (not in this repo: ~2.5 GB).
#   ./setup.sh              then   firmware/build.sh   and   configurator/build.sh
# firmware/dist (the built Betaflight WebAssembly) is in the repo, so the sim
# runs without this; it's only needed to rebuild the firmware or Configurator.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p third_party

fetch() { # dir url tag
    if [ ! -d "third_party/$1" ]; then
        git clone --depth 1 --branch "$3" "$2" "third_party/$1"
    fi
}
fetch betaflight https://github.com/betaflight/betaflight.git 2026.12.1               # f788303e
fetch betaflight-configurator https://github.com/betaflight/betaflight-configurator.git 2026.12.1  # afd130cc
fetch emsdk https://github.com/emscripten-core/emsdk.git 7.0.3                         # 6f5f24bb

(cd third_party/emsdk && ./emsdk install 7.0.3 && ./emsdk activate 7.0.3)
echo "Ready. Build: firmware/build.sh, configurator/build.sh"
