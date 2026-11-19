#!/usr/bin/env python3
"""C12B 配置入口：默认只读检查，显式 --mode send 才选择实机发送。

所有 MPC、1 ms 填充、TCP/ACK 与提交仍由现有 C++ 入口完成。
START 必须来自控制器已接受的静止命令，不得复制伺服诊断或离线起点。
"""
import argparse
import importlib.util
from pathlib import Path
import subprocess
import sys

REPO = Path(__file__).resolve().parents[2]

CONTROLLER_IP = "10.27.1.2"
CONTROLLER_WEB_ORIGIN = "http://10.27.1.254:5613"
START = None  # 六轴已接受命令位置，rad；不能用伺服反馈代填。
GOALS = []  # 首次联调先设置 [START.copy()]，仅保持。
INITIAL_COMMAND_UNIX_S = None  # START 的真实采集时刻；不能填程序启动时刻冒充。
SPEED = .1
MAX_TARGET_STEP_RAD = .001  # 初次联调仅容许小步；保持测试的目标变化应为零。
MAX_S = 5.
MODEL_IDENTITY = None  # 从本次纯录制预检结果读取并核对。
HARDWARE_CONFIRMED = {
    "robot_model_confirmed": False,
    "identity_joint_mapping_confirmed": False,
    "bare_flange_confirmed": True,  # 用户已确认当前为裸法兰（2026-11-17）。
    "virtual_base_frame_confirmed": False,
    "trajectory_mode_ready": False,
}
BUILD_DIR = REPO / "build-deps/c12b-hardware/build"
ASSET_DIR = REPO / "assets/environment_fields/c12b_proxy_30mm"
OUTPUT_DIR = REPO / "example/python/output/c12b_realtime"


def configured_entry():
    spec = importlib.util.spec_from_file_location("c12b_shared_sender", Path(__file__).with_name("optimized_realtime.py"))
    entry = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(entry)
    for key in ("CONTROLLER_IP", "CONTROLLER_WEB_ORIGIN", "START", "GOALS", "INITIAL_COMMAND_UNIX_S",
                "SPEED", "MAX_TARGET_STEP_RAD", "MAX_S", "MODEL_IDENTITY", "HARDWARE_CONFIRMED",
                "BUILD_DIR", "ASSET_DIR", "OUTPUT_DIR"):
        setattr(entry, key, globals()[key])
    return entry


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("inspect", "recording", "send"), default="inspect")
    parser.add_argument("--offline", action="store_true", help="inspect 使用已采集信息，完全不访问网络")
    parser.add_argument("--validate-only", action="store_true", help="仅准备与预热，不发送轨迹")
    parser.add_argument("--profile", choices=("baseline", "low-latency"), default="low-latency")
    parser.add_argument("--build-dir", type=Path, default=BUILD_DIR)
    parser.add_argument("--output-dir", type=Path, default=OUTPUT_DIR)
    args = parser.parse_args(argv)
    if args.mode == "inspect":
        command = [sys.executable, str(REPO / "tools/run_c12b_preflight.py"),
                   "--web-url", CONTROLLER_WEB_ORIGIN, "--controller-ip", CONTROLLER_IP,
                   "--build-dir", str(args.build_dir.resolve()), "--output-dir", str(args.output_dir.resolve())]
        if args.offline:
            command.append("--offline")
        return subprocess.call(command, cwd=REPO)
    if args.offline:
        parser.error("--offline 仅用于 inspect；发送前必须重新读取实际控制器")
    entry = configured_entry()
    command = ["--profile", args.profile, "--build-dir", str(args.build_dir.resolve()),
               "--output-dir", str(args.output_dir.resolve())]
    if args.mode == "recording":
        command.append("--recording")
    if args.validate_only:
        command.append("--validate-only")
    return entry.main(command)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as error:
        print(f"C12B preparation error: {error}", file=sys.stderr)
        raise SystemExit(1)
