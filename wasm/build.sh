#!/usr/bin/env bash
# Build the CCH street engine to WASM (ES6 module + embind).
#
# Prerequisites:
#   - emscripten (em++) on PATH
#   - RoutingKit cloned + built FOR WASM as a sibling of this repo:
#       git clone https://github.com/RoutingKit/RoutingKit ../RoutingKit
#       (cd ../RoutingKit && emmake make CFLAGS='-O3 -sUSE_ZLIB=1' lib/libroutingkit.a)
#     (the archive must be emscripten-compiled; a native .a will not link)
set -euo pipefail
cd "$(dirname "$0")/.."

RK=../RoutingKit
em++ -O3 -std=c++17 -fwasm-exceptions \
  wasm/engine.cpp \
  -I "$RK/include" \
  "$RK/lib/libroutingkit.a" \
  -lembind \
  -sMODULARIZE=1 -sEXPORT_ES6=1 -sEXPORT_NAME=createEngine \
  -sALLOW_MEMORY_GROWTH=1 \
  -sENVIRONMENT=web,worker,node \
  -o dist/engine.mjs
echo "built dist/engine.mjs + dist/engine.wasm"
