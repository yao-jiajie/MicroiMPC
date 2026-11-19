#!/usr/bin/env python3
"""Configure the optimized C++ sender by editing the constants below.

Run through build-deps/run_microimpc.sh. Empty CONTROLLER_IP selects recording;
--validate-only checks preparation without sending, and --recording forces the
no-network path even when an IP is configured. All control/send work stays in C++.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys

REPO = Path(__file__).resolve().parents[2]

# --- Edit this section, as in realtime.py. Joint values are radians. ---
CONTROLLER_IP = ""  # Empty: recording only. Nonempty: Agilebot TCP sender.
CONTROLLER_WEB_ORIGIN = ""  # Explicit http://IPv4:port for read-only hardware/model checks.
START = None  # Six controller-accepted command positions, measured at rest.
GOALS = []  # One or more six-position lists; each goal settles before the next.
SPEED = 0.1  # Scale velocity/acceleration/jerk limits together.
MAX_TARGET_STEP_RAD = 0.05
MAX_S = 30.0

# Use the actual acquisition time of START, not the launch time. C++ verifies
# freshness immediately before connecting. Recording/validation need no stamp.
INITIAL_COMMAND_UNIX_S = None
MODEL_IDENTITY = None  # Copy model_identity from the preparation result after review.
HARDWARE_CONFIRMED = {
    "robot_model_confirmed": False,
    "identity_joint_mapping_confirmed": False,
    "bare_flange_confirmed": False,
    "virtual_base_frame_confirmed": False,
    "trajectory_mode_ready": False,
}

PROFILE = "low-latency"  # Four lanes/RR1/residency; "baseline" keeps seven lanes.
BUILD_DIR = REPO / "build-deps/openloop-transfer"
ASSET_DIR = REPO / "assets/environment_fields/c12a_frame_30mm"
OUTPUT_DIR = Path(__file__).resolve().parent / "output/optimized_realtime"
AUDIT_ORIGINAL_GEOMETRY = True  # Post-run virtual-geometry audit, outside cycle timing.
# N=32, 16 ms / segment, MIR direct, 30 mm environment / 1 mm self clearance
# come from the shared working_set8 configuration and selected asset.


def make_session(*, recording: bool = False) -> dict:
    from run_optimized_sequence import joint

    if START is None:
        raise ValueError("请在文件顶部填写 START（六轴已接受命令位置，单位 rad）")
    start = joint(START, "START")
    if not isinstance(GOALS, list) or not GOALS:
        raise ValueError("请在文件顶部填写 GOALS，例如 [START.copy()] 用于保持测试")
    targets = [{"name": f"target_{i + 1:02d}", "position": joint(q, f"GOALS[{i}]")}
               for i, q in enumerate(GOALS)]
    if not isinstance(CONTROLLER_IP, str):
        raise ValueError("CONTROLLER_IP 必须是字符串，留空表示无网络录制")
    address = CONTROLLER_IP.strip()
    hardware = bool(address) and not recording
    return {
        "schema": "microimpc.virtual-realtime-session.v1",
        "environment_mode": "virtual", "virtual_scene_frame": "robot_base",
        "transport": "agilebot" if hardware else "recording",
        "controller_ip": address if hardware else "",
        "controller_web_origin": CONTROLLER_WEB_ORIGIN if hardware else "",
        "tcp_port": 5604, "udp_port": 5605, "ack_timeout_s": .020,
        "use_feedback": False, "queued_work_cap_s": 0.0,
        "initial_command_source": "controller_accepted_command_at_rest",
        "initial_command_unix_s": INITIAL_COMMAND_UNIX_S,
        "initial_command_rad": start,
        "initial_velocity_rad_s": [0.0] * 6, "initial_acceleration_rad_s2": [0.0] * 6,
        "targets": targets, "speed_scale": SPEED,
        "maximum_target_step_rad": MAX_TARGET_STEP_RAD, "max_duration_s": MAX_S,
        "model_identity": MODEL_IDENTITY, **HARDWARE_CONFIRMED,
        "audit_original_geometry": AUDIT_ORIGINAL_GEOMETRY,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--validate-only", action="store_true", help="只预检，不发送")
    parser.add_argument("--recording", action="store_true", help="强制无网络录制，即使已填写 IP")
    parser.add_argument("--profile", choices=("baseline", "low-latency"), default=PROFILE)
    parser.add_argument("--build-dir", type=Path, default=BUILD_DIR)
    parser.add_argument("--output-dir", type=Path, default=OUTPUT_DIR)
    args = parser.parse_args(argv)

    # Delegate to the existing launcher, including its build identity checks,
    # native process-group cancellation and mandatory hardware session gates.
    import run_optimized_realtime as launcher

    session = make_session(recording=args.recording)
    if session["transport"] == "agilebot" and not args.validate_only and INITIAL_COMMAND_UNIX_S is None:
        raise ValueError("实机启动需要 START 的真实采集时间 INITIAL_COMMAND_UNIX_S")
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    session_path = output / "input_session.json"
    session_path.write_text(json.dumps(session, indent=2, allow_nan=False) + "\n")
    command = [str(REPO / "tools/run_optimized_realtime.py"),
               "--session", str(session_path), "--profile", args.profile,
               "--build-dir", str(args.build_dir.resolve()),
               "--asset-dir", str(ASSET_DIR.resolve()), "--output-dir", str(output)]
    if args.validate_only:
        command.append("--validate-only")
    print(f"优化发送入口：{session['transport']}，profile={args.profile}，配置={session_path}", flush=True)
    saved_argv = sys.argv
    try:
        sys.argv = command
        return launcher.main()
    finally:
        sys.argv = saved_argv


# Keep imports light: --help and configuration editing need no SDK import.
sys.path.insert(0, str(REPO / "tools"))

if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as error:
        print(f"Optimized realtime error: {error}", file=sys.stderr)
        raise SystemExit(1)
