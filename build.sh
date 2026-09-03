#!/bin/bash

# microi_mpc - Build Script
# Copyright (c) 2026 Micro-I
# Author: zhaowen.zhang

# Incremental build of microi_mpc (tests + examples + MORA), then run ctest.
# Set CLEAN_BUILD=1 to remove the build directory before configuring.

set -euo pipefail

# --- Configuration ---
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-build}"
BUILD_TYPE="${BUILD_TYPE:-Release}"
BUILD_JOBS="${BUILD_JOBS:-$(nproc)}"
CLEAN_BUILD="${CLEAN_BUILD:-0}"

cd "$ROOT_DIR"

echo "--- Starting microi_mpc build (${BUILD_TYPE}) ---"

if [[ "$CLEAN_BUILD" == "1" && -d "$BUILD_DIR" ]]; then
  echo "Removing existing build directory: ${BUILD_DIR}"
  rm -rf "$BUILD_DIR"
fi

echo "Configuring with CMake..."
cmake -S . -B "$BUILD_DIR" \
  -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
  -DMICROI_MPC_BUILD_TESTS=ON \
  -DMICROI_MPC_BUILD_EXAMPLES=ON \
  -DMICROI_MPC_WITH_MORA=ON \
  -DMICROI_MPC_WITH_CBF=ON \
  -DMICROI_MPC_WITH_MIR=ON \
  -DMICROI_MPC_BUILD_VIZ=ON

echo "Compiling with ${BUILD_JOBS} parallel jobs..."
cmake --build "$BUILD_DIR" -j"$BUILD_JOBS"

echo "Running tests..."
ctest --test-dir "$BUILD_DIR" --output-on-failure

echo ""
echo "--- Build successful! ---"
# Optional install:
# cmake --install "$BUILD_DIR"
