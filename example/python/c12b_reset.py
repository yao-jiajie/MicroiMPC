#!/usr/bin/env python3
"""Return the C12B to c12b_targets.json::start with a precomputed MIR motion.

Default: recording only, with an explicit --start-deg. --mode send automatically
checks stationary feedback for this independent reset. C++ owns the 1 ms loop.
This is scene-pose positioning, not mechanical homing; collision avoidance is off.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
import c12b_comm_test as comm

REPO = comm.REPO
TARGET_FILE = Path(__file__).with_name("c12b_targets.json")


def scene_start():
    goal = json.loads(TARGET_FILE.read_text())["start"]
    if (not isinstance(goal, list) or len(goal) != 6 or
            any(isinstance(q, bool) or not isinstance(q, (int, float)) or not math.isfinite(q) for q in goal)):
        raise ValueError("c12b_targets.json 的 start 必须是六个有限关节角，单位 rad")
    return goal


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("recording", "send"), default="recording")
    parser.add_argument("--start-deg", help="仅无网络录制：六个逗号分隔的起点角度，单位度")
    parser.add_argument("--output-dir", type=Path, help="新目录，保存轨迹、报文、ACK 及构建身份")
    args = parser.parse_args(argv)
    hardware = args.mode == "send"
    if hardware and args.start_deg is not None:
        raise ValueError("实机起点自动采集并核对静止反馈；--start-deg 仅供录制")
    if not hardware and args.start_deg is None:
        raise ValueError("默认不发送；请用 --start-deg 提供离线起点，或显式 --mode send")
    goal = scene_start()
    start = None if hardware else comm.parse_degrees(args.start_deg)
    binary = comm.ensure_native()  # Compilation and identity checks precede the live observation.
    output = (args.output_dir or REPO / "example/python/output/c12b_reset" /
              datetime.now().strftime("%Y%m%d_%H%M%S_%f")).resolve()
    output.mkdir(parents=True, exist_ok=False)
    if hardware:
        web = comm.ReadOnlyWeb(comm.WEB)
        profile = comm.inspect(web, comm.IP)
        comm.check_model(profile, comm.MODEL)
        print(f"只读核对：{profile['robot']['robotModel']}，控制状态 {profile['control_status']}。", flush=True)
        print("复位目标是场景初始关节姿态，不是六轴零角度。", flush=True)
        print("目标 J1～J6（度）：", [round(math.degrees(q), 6) for q in goal], flush=True)
        start, observed, control, evidence = comm.stationary_feedback_start(web, purpose="独立场景复位")
        source = "stationary_servo_feedback_scene_reset"
    else:
        profile = json.loads((REPO / "assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json").read_text())
        comm.check_model(profile, comm.MODEL)
        observed, control, source, evidence = None, None, "offline_explicit_start", None
    (output / "hardware_profile.json").write_text(json.dumps(profile, ensure_ascii=False, indent=2) + "\n")
    request = {
        "schema": "microimpc.agilebot-scene-reset-request.v1",
        "operation": "reset", "transport": "agilebot" if hardware else "recording",
        "urdf": str(comm.MODEL), "target_file": str(TARGET_FILE.resolve()),
        "start_rad": start, "goal_rad": goal,
        "controller_ip": comm.IP if hardware else "", "tcp_port": 5604,
        "command_source": source, "command_observed_unix_s": None, "control_status": control,
        "start_source": "stationary-feedback" if hardware else "offline-explicit",
        "start_observed_unix_s": observed, "feedback_initialization": evidence,
        "wire_profile": "native16", "send_schedule": "paced", "ack_timeout_ms": 20,
    }
    identity = {
        "schema": "microimpc.c12b-scene-reset-inputs.v1",
        "entry_sha256": comm.sha(Path(__file__)), "target_file_sha256": comm.sha(TARGET_FILE),
        "robot_urdf_sha256": comm.sha(comm.MODEL),
        "helper_identity": json.loads((comm.BUILD / "identity.json").read_text()),
    }
    (output / "build_identity.json").write_text(json.dumps(identity, indent=2) + "\n")
    print("起点（度）：", [round(math.degrees(q), 6) for q in start], flush=True)
    print("场景初始点（度）：", [round(math.degrees(q), 6) for q in goal], flush=True)
    segments = max(1, math.ceil(max(abs(a-b) for a,b in zip(start, goal)) / math.pi))
    if segments > 1:
        print(f"总位移超过 180°，自动分 {segments} 段 MIR 复位；每段各轴位移≤180°，中间目标停稳，保持同一条轨迹流。", flush=True)
    print("MIR 六轴同步就位；速度≤5°/s，加速度≤10°/s²，jerk≤50°/s³；单次执行。", flush=True)
    print("不加载碰撞场景或距离场，不运行 MPC。native16，16 ms 节拍，数据 ACK 上限 20 ms。", flush=True)
    print(f"模式：{args.mode}；日志：{output}", flush=True)
    if hardware:
        print("发送后有保守排空等待；Ctrl+C 请求协议停止，不自动重试。", flush=True)
    code = comm.run_native(binary, request, output, timeout_s=150)
    result_file = output / "result.json"
    if result_file.is_file():
        result = json.loads(result_file.read_text())
        print(json.dumps({key: result.get(key) for key in
            ("passed", "operation", "reset_segment_count", "start_basis", "previous_command_continuity_verified",
             "duration_s", "samples", "tcp_opened", "sent_packets",
             "acknowledged_packets", "maximum_ack_ms", "stop_requested", "stop_acknowledged",
             "trajectory_rpc_exited", "physical_arrival_verified", "collision_checked", "error")},
             ensure_ascii=False, indent=2), flush=True)
    else:
        print(f"未生成结果，请查看 {output / 'native.log'}", file=sys.stderr)
    if hardware:
        try:
            q = comm.feedback(web)
            after = {"observed_unix_s": time.time(), "servo_feedback_rad": q,
                     "control_status": web.rpc("/rpc/controller/getCtrlStatus")["data"]["data"]}
            if code != 0:
                try:
                    after["active_alarms"] = web._request('/active_alarm_server',
                        {"cmd": "get_unreset_errors", "param": {"type": "ALL", "language": "zh-CN"}})
                except (ValueError, KeyError, OSError) as error:
                    after["alarm_read_error"] = str(error)
            (output / "after_readonly.json").write_text(json.dumps(after, indent=2) + "\n")
            print("结束关节反馈（度，仅诊断）：", [round(math.degrees(v), 6) for v in q])
            print("结束反馈减场景初始点（度）：", [round(math.degrees(a-b), 6) for a,b in zip(q, goal)])
            print("结束控制状态：", after["control_status"])
            if "active_alarms" in after:
                print("结束活动报警：", json.dumps(after["active_alarms"], ensure_ascii=False))
        except (ValueError, KeyError, OSError) as error:
            print(f"结束只读核对失败：{error}；请现场查看状态。", file=sys.stderr)
    return code


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("已取消。", file=sys.stderr)
        raise SystemExit(130)
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as error:
        print(f"场景复位未完成：{error}", file=sys.stderr)
        raise SystemExit(1)
