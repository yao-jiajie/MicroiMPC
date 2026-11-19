#!/usr/bin/env python3
"""C12B 通讯微动：默认无网络录制，--mode hold/move 由操作者显式启动实机。

先 hold 验证 TCP/ACK，再 move（默认 J6 +0.2°，不自动返回）。
MIR 预计算和 1 ms 分包/TCP/ACK/停止全部在 C++，不加载虚拟 CNC 或求解 MPC。
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
from agilebot_hardware import ReadOnlyWeb, finite, inspect
from agilebot_model_check import check_model
from optimized_realtime_build import sha, verify

PRODUCT_BUILD = REPO / "build-deps/c12b-nonlinear-restoration/product"
BUILD = REPO / "build-deps/c12b-nonlinear-restoration/comm-native"
MODEL = REPO / "assets/robot_models/agilebot_c12b_v3/robot_link.urdf"
WEB = "http://10.27.1.254:5613"
IP = "10.27.1.2"


def parse_degrees(text):
    values = [float(value) for value in text.replace("，", ",").split(",")]
    if len(values) != 6 or any(not math.isfinite(value) for value in values):
        raise ValueError("需要六个有限关节角，单位度，以逗号分隔")
    return [math.radians(value) for value in values]


def runtime_environment():
    environment = os.environ.copy()
    libraries = [PRODUCT_BUILD / "product-install/lib", REPO / "build-deps/hpipm-modern/install/lib",
                 REPO / "build-deps/sdk-20261014/usr/local/lib", REPO / "build-deps/sdk-20261014/usr/lib",
                 REPO / "build-deps/install/lib"]
    environment["LD_LIBRARY_PATH"] = ":".join(map(str, libraries))
    return environment


def ensure_native():
    """Build only the independent test; keep the verified product prefix intact."""
    identity = verify(PRODUCT_BUILD)
    sources = {name: sha(REPO / "tools/agilebot_comm" / name) for name in
               ("main.cpp", "CMakeLists.txt", "packet_pacer.h", "packet_pacer_checks.cpp")}
    inputs = {"sources": sources, "product_sha256": identity["product_sha256"],
              "public_headers": identity["native_build_inputs"]["public_headers"]}
    stamp = BUILD / "identity.json"
    binary = BUILD / "agilebot_comm_test"
    if stamp.is_file() and binary.is_file():
        saved = json.loads(stamp.read_text())
        if saved.get("inputs") == inputs and saved.get("binary_sha256") == sha(binary):
            return binary
    command = ["bash", str(REPO / "build-deps/run_microimpc.sh")]
    subprocess.run(command + ["cmake", "-S", str(REPO / "tools/agilebot_comm"), "-B", str(BUILD),
        "-DCMAKE_BUILD_TYPE=Release",
        f"-Dmicroi_mpc_DIR={PRODUCT_BUILD / 'product-install/lib/cmake/microi_mpc'}",
        f"-DMICROI_MPC_HPIPM_ROOT={REPO / 'build-deps/hpipm-modern/install'}"], cwd=REPO, check=True)
    subprocess.run(command + ["cmake", "--build", str(BUILD), "-j2"], cwd=REPO, check=True)
    stamp.write_text(json.dumps({"inputs": inputs, "binary_sha256": sha(binary)}, indent=2) + "\n")
    return binary


def feedback(web):
    response = web.rpc("/rpc/motion_control/axis_group/getJointsFeedBack", {"data": {"data": 1}})
    values = response["data"]["data"]
    if not isinstance(values, list) or len(values) not in (6, 9):
        raise ValueError("未知的关节反馈格式；不能继续通讯测试")
    return [math.radians(finite(value)) for value in values[:6]]


def live_start(web):
    if not sys.stdin.isatty():
        raise ValueError("实机测试需要交互终端输入刚观察的已接受静止命令；不会从反馈自动初始化")
    print("\n请先在厂家界面完成使能，并确认机械臂静止。实时轨迹模式将由 C++ 请求进入及退出。")
    print("读取此刻控制器已接受的六轴命令角（度）；回零后也须核对实际值，不能默认六轴为 0。")
    print("起点应取最近一次已成功执行并停稳的关节目标；网页当前关节反馈只用于核对。")
    print("只有反馈读数、尚未停稳或不知道已接受命令时，请 Ctrl+C 退出。", flush=True)
    start = parse_degrees(input("已接受且静止的命令 J1,...,J6（度）: "))
    observed = time.time()  # Operator reports a current observation here, not at process startup.
    first = feedback(web)
    time.sleep(.1)
    second = feedback(web)
    if max(abs(a - b) for a, b in zip(first, second)) > math.radians(.01):
        raise ValueError("反馈仍在变化，拒绝开启轨迹 TCP")
    if max(abs(a - b) for a, b in zip(start, second)) > math.radians(.1):
        raise ValueError("输入命令与静止反馈相差超过 0.1°；请核对起点，反馈不会代替命令")
    control = web.rpc("/rpc/controller/getCtrlStatus")["data"]["data"]
    if control != 1:
        raise ValueError(f"控制状态 {control}，需要 ENGAGED_S=1；本工具不解除急停或使能")
    return start, observed, control


def stationary_feedback_start(web, *, purpose="独立通讯测试"):
    """Check rest feedback for an independent action, not a command-state getter."""
    def rest_status():
        result = {}
        for field, method, required in (("control", "getCtrlStatus", 1),
                                        ("servo", "getServoStatus", 1),
                                        ("robot", "getRobotStatus", 0)):
            value = web.rpc(f"/rpc/controller/{method}")["data"]["data"]
            if type(value) is not int or value != required:
                raise ValueError(f"自动反馈起点要求已使能且空闲：{method}={value}，期望 {required}；不发送轨迹")
            result[field] = value
        return result

    before = rest_status()
    print(f"自动读取静止关节反馈：采集至少 0.5 s，仅用于{purpose}，不将其标为已接受命令。", flush=True)
    samples = []
    for i in range(6):
        if i:
            time.sleep(.1)
        q = feedback(web)
        samples.append({"observed_unix_s": time.time(), "q_rad": q})
    drift = max(max(s["q_rad"][j] for s in samples) - min(s["q_rad"][j] for s in samples) for j in range(6))
    span = samples[-1]["observed_unix_s"] - samples[0]["observed_unix_s"]
    if not .5 <= span <= 3 or drift > math.radians(.01):
        raise ValueError("反馈采集不满足 0.5～3 s 静止窗口或变化超过 0.01°；不发送轨迹")
    after = rest_status()
    start, observed = samples[-1]["q_rad"], samples[-1]["observed_unix_s"]
    evidence = {"rest_status_before": before, "rest_status_after": after, "samples": samples,
                "span_s": span, "maximum_joint_drift_rad": drift}
    print("自动起点（度）：", [round(math.degrees(q), 6) for q in start], flush=True)
    return start, observed, after["control"], evidence


def run_native(binary, request, output, *, timeout_s=40):
    file = output / "request.json"
    file.write_text(json.dumps(request, ensure_ascii=False, allow_nan=False, indent=2) + "\n")
    command = ["bash", str(REPO / "build-deps/run_microimpc.sh"), str(binary), str(file), str(output)]
    with (output / "native.log").open("w") as log:
        process = subprocess.Popen(command, cwd=REPO, env=runtime_environment(), stdout=log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        try:
            return process.wait(timeout=timeout_s)
        except (KeyboardInterrupt, subprocess.TimeoutExpired):
            # The C++ handler requests the protocol stop; Python never writes motion frames.
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
                print("C++ 进程未及时结束，已终止；不能据此确认控制柜已停止，请现场核对。", file=sys.stderr)
            return 130


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("recording", "hold", "move"), default="recording")
    parser.add_argument("--operation", choices=("hold", "move"), default="move", help="仅决定录制时的动作")
    parser.add_argument("--wire-profile", choices=("native16", "sdk10"), default="native16",
                        help="native16: 16点/递增时间；sdk10: 仅保持诊断，10点/线上时间填零，按厂家示例")
    parser.add_argument("--start-deg", help="仅录制：逗号分隔的六轴角度；省略时用合成零起点")
    parser.add_argument("--start-source", choices=("manual-command", "stationary-feedback"), default="manual-command",
                        help="实机起点：手输已接受命令，或显式选用自动静止反馈（仅独立通讯测试）")
    parser.add_argument("--axis", type=int, choices=range(1, 7), default=6)
    parser.add_argument("--delta-deg", type=float, default=.2, help="单次有符号增量，绝对值最多 0.5°")
    parser.add_argument("--send-schedule", choices=("paced", "burst"), default="paced",
                        help="默认两包预填充后按每包采样时长发送；burst 仅用于独立对照")
    parser.add_argument("--ack-timeout-ms", type=float, default=20,
                        help="独立通讯诊断 ACK 上限 20～200 ms；不改变产品实时配置，超 20 ms 单独计数")
    parser.add_argument("--output-dir", type=Path, help="须为新目录，保存完整请求、命令、ACK 和结果")
    args = parser.parse_args(argv)
    if not math.isfinite(args.delta_deg) or not .001 <= abs(args.delta_deg) <= .5:
        raise ValueError("--delta-deg 绝对值须在 0.001～0.5°")
    if not math.isfinite(args.ack_timeout_ms) or not 20 <= args.ack_timeout_ms <= 200:
        raise ValueError("--ack-timeout-ms 须在 20～200 ms，仅用于独立通讯诊断")
    hardware = args.mode != "recording"
    operation = args.mode if hardware else args.operation
    if args.wire_profile == "sdk10" and operation != "hold":
        raise ValueError("sdk10 仅用于静止保持诊断；实机须 --mode hold，录制须 --operation hold")
    if hardware and args.start_deg is not None:
        raise ValueError("实机起点必须在交互终端重新观察输入；--start-deg 仅用于无网络录制")
    if not hardware and args.start_source != "manual-command":
        raise ValueError("自动静止反馈起点仅适用于 --mode hold/move；录制不读取机器人")
    output = (args.output_dir or REPO / "example/python/output/c12b_comm_test" /
              datetime.now().strftime("%Y%m%d_%H%M%S_%f")).resolve()
    output.mkdir(parents=True, exist_ok=False)
    binary = ensure_native()  # No robot connection; finish compilation before the observation.
    profile_path = REPO / "assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json"
    if hardware:
        web = ReadOnlyWeb(WEB)
        profile = inspect(web, IP)
        check_model(profile, MODEL)
        (output / "hardware_profile.json").write_text(json.dumps(profile, ensure_ascii=False, indent=2) + "\n")
        print(f"只读核对：{profile['robot']['robotModel']}，控制状态 {profile['control_status']}。", flush=True)
        if args.start_source == "stationary-feedback":
            start, observed, control, evidence = stationary_feedback_start(web)
            source = "stationary_servo_feedback_test_only"
        else:
            start, observed, control = live_start(web)
            evidence, source = None, "operator_observed_accepted_command_at_rest"
    else:
        check_model(json.loads(profile_path.read_text()), MODEL)
        start = parse_degrees(args.start_deg or "0,0,0,0,0,0")
        observed, control = None, None
        evidence, source = None, "offline_synthetic"
        print("无网络录制：合成/指定起点，不打开机器人连接。", flush=True)
    request = {"schema": "microimpc.agilebot-comm-request.v1",
        "transport": "agilebot" if hardware else "recording",
        "operation": operation, "wire_profile": args.wire_profile, "urdf": str(MODEL),
        "start_rad": start, "axis": args.axis, "delta_deg": args.delta_deg,
        "controller_ip": IP if hardware else "", "tcp_port": 5604,
        "command_source": source, "start_source": args.start_source if hardware else "offline-synthetic",
        "command_observed_unix_s": observed if source == "operator_observed_accepted_command_at_rest" else None,
        "start_observed_unix_s": observed, "feedback_initialization": evidence, "control_status": control}
    request.update({"send_schedule": args.send_schedule, "ack_timeout_ms": args.ack_timeout_ms})
    print(f"动作：{request['operation']}；J{args.axis} 增量 {args.delta_deg if request['operation'] == 'move' else 0}°。"
          "单次执行，不自动返回。", flush=True)
    print("报文：" + ("sdk10，10 点/包、线上点时间戳填零；仅用于静止保持对照。" if args.wire_profile == "sdk10"
                    else "native16，16 点/包、线上点时间戳按 1 ms 递增。"), flush=True)
    print(f"发送：{args.send_schedule}；ACK 等待上限 {args.ack_timeout_ms:g} ms，超 20 ms 单独记录。", flush=True)
    print(f"日志：{output}\n开始后 Ctrl+C 请求协议停止；现场急停始终保留。", flush=True)
    code = run_native(binary, request, output)
    result_file = output / "result.json"
    if result_file.is_file():
        result = json.loads(result_file.read_text())
        print(json.dumps({name: result.get(name) for name in
            ("passed", "wire_profile", "points_per_packet", "first_packet_bytes", "send_schedule", "ack_timeout_ms", "tcp_opened",
             "start_basis", "sent_packets", "motion_packets_sent", "acknowledged_packets", "maximum_ack_ms", "failed_ack_ms", "ack_over_20ms",
             "stop_requested", "stop_acknowledged", "trajectory_rpc_entered", "trajectory_rpc_exited",
             "physical_arrival_verified", "error")}, ensure_ascii=False, indent=2))
    else:
        print(f"未生成结果，请查看 {output / 'native.log'}", file=sys.stderr)
    if hardware:
        # Observation only. Do not label packet ACKs as physical arrival.
        try:
            after = {"observed_unix_s": time.time(), "servo_feedback_rad": feedback(web),
                     "control_status": web.rpc("/rpc/controller/getCtrlStatus")["data"]["data"]}
            (output / "after_readonly.json").write_text(json.dumps(after, indent=2) + "\n")
            print("结束后关节反馈（度，仅诊断）：", [round(math.degrees(q), 5) for q in after["servo_feedback_rad"]])
            print("结束后控制状态：", after["control_status"])
        except (ValueError, KeyError, OSError) as error:
            print(f"结束后只读查询失败：{error}；请现场查看状态。", file=sys.stderr)
    return code


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("已取消。", file=sys.stderr)
        raise SystemExit(130)
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as error:
        print(f"通讯测试未完成：{error}", file=sys.stderr)
        raise SystemExit(1)
