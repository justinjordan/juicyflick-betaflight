#!/bin/bash
# Build the Betaflight Configurator (an unmodified release checkout) and host
# it at configurator/app/ with one addition: a <script> tag in index.html that
# loads the virtual USB port connected to the simulator (virtual-serial.js).
#
# The source is third_party/betaflight-configurator (from setup.sh) or, when
# CONFIGURATOR_SRC names another folder, that one; either is cloned at TAG if
# missing. Vercel runs this on every deploy (vercel.json), so moving to a new
# Configurator release is a change to TAG here (and in setup.sh).
set -euo pipefail

TAG=2026.12.1
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
SRC="${CONFIGURATOR_SRC:-$ROOT/third_party/betaflight-configurator}"
APP="$HERE/app"

if [ ! -d "$SRC" ]; then
    git clone --depth 1 --branch "$TAG" https://github.com/betaflight/betaflight-configurator.git "$SRC"
fi

cd "$SRC"
[ -d node_modules ] || npm ci --ignore-scripts --no-audit --no-fund
npx vite build

rm -rf "$APP"
cp -R "$SRC/src/dist" "$APP"
cp "$HERE/virtual-serial.js" "$APP/fpvsim-virtual-serial.js"
cp "$SRC/LICENSE" "$APP/LICENSE" # GPLv3, shipped with the hosted copy

# Load the virtual port before the Configurator's own scripts
node - "$APP/index.html" <<'JS'
const fs = require("fs");
const p = process.argv[2];
let s = fs.readFileSync(p, "utf8");
const tag = '<script src="./fpvsim-virtual-serial.js"></script>';
if (!s.includes(tag)) s = s.replace("<head>", "<head>\n        " + tag);
fs.writeFileSync(p, s);
JS
echo "Configurator ready at configurator/app/"
