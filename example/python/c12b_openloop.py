#!/usr/bin/env python3
"""Run/replay the C12B virtual CNC task without opening a robot transport.

The native C++ driver owns MPC and analytic command propagation. The start and
17 targets in c12b_targets.json are offline configurations, not hardware commands.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

REPO = Path(__file__).resolve().parents[2]
BUILD = REPO / "build-deps/c12b-hardware/build"
OUTPUTS = {
    "baseline": Path(__file__).resolve().parent / "output/c12b_openloop",
    "low-latency": Path(__file__).resolve().parent / "output/c12b_openloop_accelerated",
}
PROFILES = {
    "baseline": ("working_set8", "paced"),
    "low-latency": ("working_set8", "paced-rr1-residency"),
}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-viz", action="store_true", help="只运行并导出，不打开 3D 窗口")
    parser.add_argument("--replay-only", action="store_true", help="播放已保存且配置匹配的完整结果")
    parser.add_argument("--profile", choices=tuple(PROFILES), default="low-latency",
                        help="低时延组使用七路 RR1、CPU 驻留及八次 QP 上限；baseline 保留普通调度")
    parser.add_argument("--build-dir", type=Path, default=BUILD)
    parser.add_argument("--output-dir", type=Path, default=None)
    args = parser.parse_args(argv)
    build = args.build_dir.resolve()
    output = (args.output_dir or OUTPUTS[args.profile]).resolve()
    qp_profile, execution_profile = PROFILES[args.profile]
    # Both product/native source identity and public-header ABI must match.
    sys.path.insert(0, str(REPO / "tools"))
    from optimized_realtime_build import verify
    verify(build)
    command = [sys.executable, str(REPO / "tools/run_optimized_sequence.py"),
               "--targets", str(Path(__file__).with_name("c12b_targets.json")),
               "--asset-dir", str(REPO / "assets/environment_fields/c12b_proxy_30mm"),
               "--native-dir", str(build / "native"),
               "--product-prefix", str(build / "product-install"),
               "--viewer", str(build / "viewer/microi_mpc_scene_viz"),
               "--qp-profile", qp_profile, "--execution-profile", execution_profile,
               "--output-dir", str(output), "--skip-build", "--no-viz"]
    if args.replay_only:
        command.append("--replay-only")
    status = subprocess.call(command, cwd=REPO)
    if status or args.no_viz:
        return status
    subprocess.run(["bash", str(REPO / "build-deps/run_microimpc.sh"), "cmake",
                    "-S", str(REPO / "tools/trajectory_viz"), "-B", str(build / "viewer"),
                    "-DCMAKE_BUILD_TYPE=Release",
                    f"-Dmicroi_mpc_DIR={build}/product-install/lib/cmake/microi_mpc",
                    f"-DMICROI_MPC_HPIPM_ROOT={REPO}/build-deps/hpipm-modern/install"],
                   cwd=REPO, check=True)
    subprocess.run(["cmake", "--build", str(build / "viewer"),
                    "--target", "microi_mpc_scene_viz", "-j2"], cwd=REPO, check=True)
    request = json.loads((output / "report.json").read_text())["request"]
    # Show the accepted command trajectory first; Up/Down selects the reference.
    viewer = ["bash", str(REPO / "build-deps/run_microimpc.sh"),
              str(build / "viewer/microi_mpc_scene_viz"), request["scene_dir"],
              "--path", str(output / "actual_4ms.csv"),
              "--path", str(output / "reference_16ms.csv"),
              "--sample-period", "0.004", "--sample-period", "0.016",
              "--targets", str(output / "target_positions.csv"), "--play",
              "--no-decimate", "--no-tools", "--no-info", "--no-collision",
              "--safe", str(request["safe_distance_m"]),
              "--trace-overlay", "--window", "1280,800"]
    environment = os.environ.copy()
    environment["LD_LIBRARY_PATH"] = str(build / "product-install/lib") + ":" + environment.get("LD_LIBRARY_PATH", "")
    environment.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
    print("C12B：默认连续播放实际命令轨迹；上下键切换参考，空格暂停，R 重播。", flush=True)
    return subprocess.call(viewer, cwd=REPO, env=environment)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        print(f"C12B open-loop error: {error}", file=sys.stderr)
        raise SystemExit(1)
