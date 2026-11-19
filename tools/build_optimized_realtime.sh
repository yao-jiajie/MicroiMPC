#!/usr/bin/env bash
set -euo pipefail
repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_dir"
if [[ $# -gt 1 ]]; then
  echo "Usage: tools/build_optimized_realtime.sh [BUILD_DIRECTORY]" >&2
  exit 2
fi
build_dir="$(realpath -m -- "${1:-$repo_dir/build-deps/optimized-realtime}")"
product_prefix="$build_dir/product-install"
hpipm_prefix="$repo_dir/build-deps/hpipm-modern/install"
if [[ -L "$product_prefix" || -L "$build_dir/native" ]]; then
  echo "Refusing to rebuild through a symbolic link into a frozen prefix; choose a fresh BUILD_DIRECTORY." >&2
  exit 2
fi
bash build-deps/run_microimpc.sh cmake -S . -B "$build_dir/product-build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$product_prefix" \
  -DMICROI_MPC_HPIPM_ROOT="$hpipm_prefix" -DMICROI_MPC_INSTALL_CPP=ON \
  -DMICROI_MPC_BUILD_TESTS=ON -DMICROI_MPC_BUILD_PYTHON_MODULE=ON \
  -DMICROI_MPC_BUILD_EXAMPLES=ON -DMICROI_MPC_BUILD_VIZ=OFF \
  -DMICROI_MPC_BUNDLE_RUNTIME_LIBS=OFF
bash build-deps/run_microimpc.sh cmake --build "$build_dir/product-build" \
  --target microi_mpc_tests microi_mpc_python microi_mpc_regulate_realtime -j3
bash build-deps/run_microimpc.sh cmake --install "$build_dir/product-build"
bash build-deps/run_microimpc.sh cmake -S tools/environment_bspline -B "$build_dir/native" \
  -DCMAKE_BUILD_TYPE=Release -Dmicroi_mpc_DIR="$product_prefix/lib/cmake/microi_mpc" \
  -DMICROI_MPC_HPIPM_ROOT="$hpipm_prefix"
bash build-deps/run_microimpc.sh cmake --build "$build_dir/native" \
  --target run_target_sequence run_optimized_realtime run_feedback_sequence realtime_profile_checks cpu_residency_checks sampling_density_checks offline_cycle_policy_checks robot_hardware_probe -j3
"$build_dir/native/realtime_profile_checks"
"$build_dir/native/offline_cycle_policy_checks"
bash build-deps/run_microimpc.sh env \
  LD_LIBRARY_PATH="$product_prefix/lib:$hpipm_prefix/lib:$repo_dir/build-deps/sdk-20261014/usr/local/lib:$repo_dir/build-deps/sdk-20261014/usr/lib:$repo_dir/build-deps/install/lib" \
  "$build_dir/native/sampling_density_checks"
c++ -O2 -std=c++17 -pthread tools/cpu_idle_residency.cpp -o "$build_dir/cpu_idle_residency"
python3 tools/optimized_realtime_build.py --record --build-dir "$build_dir"
