#!/usr/bin/env bash
# Build the native street-index builder against a native RoutingKit build.
#
# Prerequisite: clone + build RoutingKit as a sibling of this repo's root
#   git clone https://github.com/RoutingKit/RoutingKit ../RoutingKit
#   (cd ../RoutingKit && make)          # produces lib/libroutingkit.a
#
# On macOS, RoutingKit's OpenMP use needs libomp (brew install libomp); if the
# link fails on -fopenmp, drop the flag — the builder just runs single-threaded.
set -euo pipefail
cd "$(dirname "$0")/.."

RK=../RoutingKit
mkdir -p build
c++ -O3 -std=c++17 -fopenmp \
  native/build_index.cpp \
  -I "$RK/include" \
  "$RK/lib/libroutingkit.a" \
  -lz \
  -o build/build_index
echo "built build/build_index"
