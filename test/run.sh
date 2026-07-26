#!/usr/bin/env bash
# Golden tests: wasm distances must match the native RoutingKit run exactly,
# for all three Monaco profiles.
set -euo pipefail
cd "$(dirname "$0")/.."
for p in pedestrian bicycle car; do
  node test/test.mjs "$p" "data/monaco-$p.bin" "data/golden-$p.txt"
done
