#!/usr/bin/env bash
# 构建 Heavy_Robot。需要已安装 IgH（/usr/local/include/ecrt.h + libethercat）。
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-$ROOT/build-simple}"

cmake -S "$ROOT" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD_DIR" -j"$(nproc)"

echo "==> done: $BUILD_DIR/heavy_robot"
