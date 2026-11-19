#!/usr/bin/env python3
"""C12B first-goal/prefix MPC test; default validates offline, --mode send moves the arm.

The default selects targets[0]; --target-count 2, 6, 16 or 17 selects that task prefix.
C++ owns MIR, MPC, geometry and
the complete wire loop. Hardware starts from a completed reset command,
cross-checked against fresh stationary feedback without manual angle input.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import importlib.util
import json
import math
import os
import signal
from pathlib import Path
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
import c12b_comm_test as comm

REPO = comm.REPO
TASK = Path(__file__).with_name('c12b_targets.json')
BUILD = REPO / 'build-deps/c12b-nonlinear-restoration/goal-native'
ASSET = REPO / 'assets/environment_fields/c12b_proxy_30mm'
SPEED = .5
SIX_GOAL_LIMIT_SCALES = {'velocity': .5, 'acceleration': 1., 'jerk': 1.}
SIXTEEN_GOAL_LIMIT_SCALES = {'velocity': .5, 'acceleration': 1., 'jerk': 1.}
ALL_GOAL_LIMIT_SCALES = {'velocity': .5, 'acceleration': 1., 'jerk': 1.}
MAX_S = 60
POSTCHECK_TOLERANCE_DEG = .01
# Cabinet sends use the original two-packet startup and 16 ms work budget.
# Single/two-goal hardware evidence uses uniform 0.5. Six-target tests use
# velocity 0.5; the all-target restoration experiment uses the same limits.
# Acceleration/jerk stay at 1 in these split-limit prefixes.
TWO_GOAL_HARDWARE_READY = True
TWO_GOAL_WORK_CAP_MS = 0
SIX_GOAL_HARDWARE_READY = True
SIXTEEN_GOAL_HARDWARE_READY = True
ALL_GOALS_HARDWARE_READY = True


def motion_limit_scales(target_count):
    if target_count == 17:
        return dict(ALL_GOAL_LIMIT_SCALES)
    if target_count == 16:
        return dict(SIXTEEN_GOAL_LIMIT_SCALES)
    return dict(SIX_GOAL_LIMIT_SCALES) if target_count == 6 else dict.fromkeys(SIX_GOAL_LIMIT_SCALES, SPEED)


def motion_limit_scale(target_count):
    """Legacy uniform scale; null explicitly denotes separate derivative scales."""
    scales = motion_limit_scales(target_count)
    return next(iter(scales.values())) if len(set(scales.values())) == 1 else None


def active_alarms(web):
    value = web._request('/active_alarm_server',
        {'cmd': 'get_unreset_errors', 'param': {'type': 'ALL', 'language': 'zh-CN'}})
    if not isinstance(value, list):
        raise ValueError('活动报警返回格式未知')
    return value


def hardware_postcheck(web, goal):
    """Bounded read-only observations after native exit; never feeds the MPC."""
    from run_optimized_sequence import joint
    report = {'passed': False, 'scope': 'six read-only stationary observations after native exit; not continuous tracking certification',
              'position_tolerance_deg': POSTCHECK_TOLERANCE_DEG, 'drift_tolerance_deg': POSTCHECK_TOLERANCE_DEG,
              'samples': [], 'reads': [], 'errors': []}

    def read(label, operation):
        before, wall = time.monotonic_ns(), time.time()
        try:
            value = operation()
        except (ValueError, KeyError, TypeError, OSError) as error:
            report['errors'].append(label+': '+str(error))
            value = None
        report['reads'].append({'label': label, 'steady_begin_ns': before, 'unix_begin_s': wall,
                                'steady_end_ns': time.monotonic_ns(), 'unix_end_s': time.time(), 'value': value})
        return value

    def status(phase):
        state = {}
        for name, method, expected in (('control', 'getCtrlStatus', 1), ('servo', 'getServoStatus', 1), ('robot', 'getRobotStatus', 0)):
            response = read(phase+'_'+name, lambda: web.rpc('/rpc/controller/'+method))
            try:
                value = response['data']['data']
            except (KeyError, TypeError):
                value = None
            state[name] = value
            if type(value) is not int or value != expected:
                report['errors'].append(f'{phase} {name}={value}, expected {expected}')
        return state

    try:
        report['status_before'] = status('before')
        report['active_alarms_before'] = read('alarms_before', lambda: active_alarms(web))
        for i in range(6):
            if i:
                time.sleep(.1)
            q = read('feedback', lambda: joint(comm.feedback(web), 'post-run feedback'))
            if q is not None:
                report['samples'].append({'steady_ns': time.monotonic_ns(), 'observed_unix_s': time.time(), 'q_rad': q})
        report['status_after'] = status('after')
        report['active_alarms_after'] = read('alarms_after', lambda: active_alarms(web))
    except KeyboardInterrupt:
        report['errors'].append('postcheck interrupted')
    for key in ('active_alarms_before', 'active_alarms_after'):
        if report.get(key) != []:
            report['errors'].append(key+' is nonempty or unavailable')
    samples = report['samples']
    if len(samples) != 6:
        report['errors'].append('six finite feedback observations required')
    else:
        span = (samples[-1]['steady_ns']-samples[0]['steady_ns'])*1e-9
        error = max(abs(math.degrees(s['q_rad'][j]-goal[j])) for s in samples for j in range(6))
        drift = max(math.degrees(max(s['q_rad'][j] for s in samples)-min(s['q_rad'][j] for s in samples)) for j in range(6))
        report.update(span_s=span, maximum_goal_error_deg=error, maximum_joint_drift_deg=drift,
                      observed_unix_s=samples[-1]['observed_unix_s'], servo_feedback_rad=samples[-1]['q_rad'],
                      control_status=report.get('status_after', {}).get('control'),
                      feedback_minus_goal_deg=[math.degrees(x-y) for x,y in zip(samples[-1]['q_rad'], goal)])
        if not .5 <= span <= 3:
            report['errors'].append('stationary observation span outside 0.5..3 s')
        if error > POSTCHECK_TOLERANCE_DEG:
            report['errors'].append('feedback outside target tolerance')
        if drift > POSTCHECK_TOLERANCE_DEG:
            report['errors'].append('feedback is not stationary')
    report['passed'] = not report['errors']
    return report


def finalize_hardware_result(data, postcheck, native_returncode):
    """An ESTOP/read failure must override a successful native command result."""
    data['hardware_postcheck_passed'] = postcheck['passed']
    data['physical_arrival_verified'] = bool(data.get('native_passed') is True and postcheck['passed'] is True and native_returncode == 0)
    data['passed'] = data['physical_arrival_verified']
    if not postcheck['passed']:
        detail = 'hardware postcheck failed: '+'; '.join(postcheck['errors'])
        data['failure'] = '; '.join(value for value in (data.get('failure'), detail) if value)
    elif native_returncode and not data.get('failure'):
        data['failure'] = 'native launcher did not complete normally'


def load_task():
    start, targets = load_selected_targets(1)
    return start, targets[0]


def load_selected_targets(count):
    if type(count) is not int or count not in (1, 2, 6, 16, 17):
        raise ValueError('目标数量仅允许 1、2、6、16 或 17')
    from run_optimized_sequence import joint
    task = json.loads(TASK.read_text())
    start = joint(task['start'], 'scene initial command')
    if len(task['targets']) < count:
        raise ValueError('任务文件缺少所选目标')
    targets = [{'name': target['name'], 'position': joint(target['position'], 'selected target')}
               for target in task['targets'][:count]]
    return start, targets


def ensure_native():
    product = comm.verify(comm.PRODUCT_BUILD)
    source = REPO / 'tools/c12b_first_goal'
    archives = [comm.PRODUCT_BUILD / 'native' / name for name in
                ('libexperimental_bspline_provider.a', 'external_bspline/libbspline_static.a',
                 'external_bspline/libbspline_shua.a')]
    inputs = {'product_sha256': product['product_sha256'],
              'provider_build_inputs': product['native_build_inputs'],
              'archives': {str(p): comm.sha(p) for p in archives},
              'headers': {name: comm.sha(REPO / 'tools/environment_bspline' / name) for name in
                          ('target_sequence_config.h', 'prediction_sampling.h', 'caller_affinity.h',
                           'query_realtime.h', 'cpu_residency.h')},
              'sources': {p.name: comm.sha(p) for p in source.iterdir() if p.is_file()}}
    stamp, binary = BUILD / 'identity.json', BUILD / 'c12b_first_goal'
    if stamp.is_file() and binary.is_file():
        saved = json.loads(stamp.read_text())
        if saved.get('inputs') == inputs and saved.get('binary_sha256') == comm.sha(binary):
            return binary
    command = ['bash', str(REPO / 'build-deps/run_microimpc.sh')]
    subprocess.run(command + ['cmake', '-S', str(source), '-B', str(BUILD), '-DCMAKE_BUILD_TYPE=Release',
        f'-Dmicroi_mpc_DIR={comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
        f'-DMICROI_MPC_VERIFIED_NATIVE={comm.PRODUCT_BUILD}/native',
        f'-DMICROI_MPC_HPIPM_ROOT={REPO}/build-deps/hpipm-modern/install'], cwd=REPO, check=True)
    subprocess.run(command + ['cmake', '--build', str(BUILD), '-j2'], cwd=REPO, check=True)
    stamp.write_text(json.dumps({'inputs': inputs, 'binary_sha256': comm.sha(binary)}, indent=2) + '\n')
    return binary


def reset_command(path=None):
    start, _ = load_task()
    if path is None:
        runs = sorted((REPO / 'example/python/output/c12b_reset').glob('*/result.json'))
        if not runs:
            raise ValueError('没有实机复位结果；请先运行 c12b_reset.py --mode send')
        path = runs[-1]  # A later failure must not silently fall back to an older success.
    path = Path(path).resolve()
    result = json.loads(path.read_text())
    sent = result.get('sent_packets')
    if (result.get('passed') is not True or result.get('operation') != 'reset' or
            result.get('transport') != 'agilebot' or result.get('trajectory_rpc_exited') is not True or
            result.get('stop_requested') is not False or result.get('goal_rad') != start or
            type(sent) is not int or sent <= 1 or result.get('acknowledged_packets') != sent-1):
        raise ValueError('最近一次复位没有正常完成到场景起点；不能启动 MPC')
    after = json.loads((path.parent / 'after_readonly.json').read_text())
    from run_optimized_sequence import joint
    observed = joint(after['servo_feedback_rad'], 'reset end feedback')
    if after['control_status'] != 1 or max(abs(a-b) for a,b in zip(observed, start)) > math.radians(.01):
        raise ValueError('复位结束反馈未与命令终点吻合；不能启动 MPC')
    return start, path


def prepare(output, target_count=1, queued_work_cap_ms=0, horizon=32):
    start, targets = load_selected_targets(target_count)
    speed_scale = motion_limit_scale(target_count)
    scales = motion_limit_scales(target_count)
    # The frozen asset checker supports a uniform scale. Check the full model
    # here; the independent C++ adapter checks the actual derivative bounds.
    asset_preflight_scale = speed_scale if speed_scale is not None else 1.
    goals = output / {1: 'first_target.json', 2: 'first_two_targets.json', 6: 'first_six_targets.json',
                      16: 'first_sixteen_targets.json', 17: 'all_targets.json'}[target_count]
    goals.write_text(json.dumps({'start': start, 'targets': targets}, indent=2) + '\n')
    with (output / 'asset_preparation.log').open('w') as log:
        subprocess.run([sys.executable, str(REPO / 'tools/run_optimized_sequence.py'),
            '--targets', str(goals), '--asset-dir', str(ASSET), '--qp-profile', 'working_set8',
            '--prepare-only', '--skip-build', '--product-prefix', str(comm.PRODUCT_BUILD / 'product-install'),
            '--native-dir', str(comm.PRODUCT_BUILD / 'native'), '--output-dir', str(output)],
            cwd=REPO, stdout=log, stderr=subprocess.STDOUT, check=True)
    request = json.loads((output / 'request.json').read_text())
    request.update(horizon=horizon, query_workers=7, runtime_profile='baseline', query_realtime_priority=0, cpu_residency=False,
                   hpipm_primal_check_after=0, correction_projection_iterations=0)
    (output / 'preflight_request.json').write_text(json.dumps(request, indent=2) + '\n')
    chain = [start, *(target['position'] for target in targets)]
    maximum_step = max(2.707, max(abs(a-b) for before, after in zip(chain, chain[1:])
                                for a,b in zip(before, after)) + 1e-12)
    preflight = {'schema': 'microimpc.virtual-realtime-session.v1', 'environment_mode': 'virtual',
        'virtual_scene_frame': 'robot_base', 'transport': 'recording', 'controller_ip': '',
        'initial_command_rad': start, 'initial_velocity_rad_s': [0]*6, 'initial_acceleration_rad_s2': [0]*6,
        'targets': targets, 'speed_scale': asset_preflight_scale, 'maximum_target_step_rad': maximum_step, 'max_duration_s': MAX_S,
        'output_json': str(output / 'preflight_result.json')}
    (output / 'preflight_session.json').write_text(json.dumps(preflight, indent=2) + '\n')
    with (output / 'preflight.log').open('w') as log:
        subprocess.run([str(comm.PRODUCT_BUILD / 'native/run_optimized_realtime'),
            str(output / 'preflight_request.json'), str(output / 'preflight_session.json'), '--validate-only'],
            env=comm.runtime_environment(), cwd=REPO, stdout=log, stderr=subprocess.STDOUT, check=True)
    allowed = sorted(os.sched_getaffinity(0))
    cpus = list(range(1,8))
    if not set(cpus) <= set(allowed):
        if len(allowed) < 7:
            raise ValueError('本配置需要七个可用逻辑 CPU')
        cpus = allowed[:7]
    request.update(runtime_profile='c12b_first_goal', query_realtime_priority=1, cpu_residency=True,
                   query_affinity_cpus=cpus, capture_thread_scheduler=True, max_solver_iterations=12)
    if target_count == 17:
        request.update(correction_projection_iterations=64, nonlinear_restoration_steps=4,
                       restoration_cost_increase_fraction=.05)
    if queued_work_cap_ms:
        # More optimization attempts, with the original hard gates intact.
        # C++ must admit each entire work cap against ACKed queue reserve.
        request.update(max_solver_iterations=64, prediction_max_iterations=12)
    (output / 'request.json').write_text(json.dumps(request, indent=2) + '\n')
    session = {'schema': 'microimpc.c12b-first-goal-session.v1', 'transport': 'recording',
        'controller_ip': '', 'tcp_port': 5604, 'initial_command_rad': start,
        'task_file': str(TASK.resolve()), 'task_sha256': comm.sha(TASK), 'targets': targets, 'target_count': target_count,
        'speed_scale': speed_scale, 'motion_limit_scales': scales, 'asset_preflight_scale': asset_preflight_scale,
        'max_duration_s': MAX_S, 'preflight_result': str(output / 'preflight_result.json'),
        'preflight_sha256': comm.sha(output / 'preflight_result.json'), 'horizon': horizon}
    session['prediction_seed_reset_before_target_indices'] = []
    if queued_work_cap_ms:
        session['queued_work_cap_ms'] = queued_work_cap_ms
    return request, session


def launch_native(command, output):
    """Own the native process group; cancellation does not resend a command."""
    with (output / 'native.log').open('w') as log:
        child = subprocess.Popen(command, cwd=REPO, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            return {'returncode': child.wait(timeout=210), 'cancelled': False, 'forced_termination': False}
        except (KeyboardInterrupt, subprocess.TimeoutExpired):
            forced = False
            for sig, grace in ((signal.SIGINT, 5), (signal.SIGTERM, 2), (signal.SIGKILL, None)):
                if child.poll() is not None:
                    break
                forced |= sig != signal.SIGINT
                try:
                    os.killpg(child.pid, sig)
                    child.wait(timeout=grace)
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue
            child.wait()
            return {'returncode': 130, 'cancelled': True, 'forced_termination': forced}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('validate', 'recording', 'mock', 'send'), default='validate')
    parser.add_argument('--target-count', type=int, choices=(1,2,6,16,17), default=1,
                        help='按原任务顺序运行前几个目标；默认 1，允许 2、6、16 或全部 17；目标间保持同一条流')
    parser.add_argument('--queued-work-cap-ms', type=int, choices=(0,32,48,64,80), default=0,
                        help='离线预算研究；实机只允许 0：两包预填共 32 ms，计算预算 16 ms')
    parser.add_argument('--horizon', type=int, choices=(32,), default=32,
                        help='本实机准备配置固定 N=32／512 ms')
    parser.add_argument('--reset-log', type=Path, help='默认取最近一次实机复位结果；不会跳过失败记录')
    parser.add_argument('--strict-work-budget',action='store_true',
                        help='禁用队列余量支持的偶发超时，强制每次计算 16 ms')
    parser.add_argument('--output-dir', type=Path, help='新日志目录')
    parser.add_argument('--mock-child', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--mock-fault', choices=('drop_ack', 'disconnect'), help='仅本机回环：在首个运动包注入通信异常')
    parser.add_argument('--mock-fifo', type=int, choices=(2,5,16), help='仅本机回环：模拟 FIFO 容量，默认 16 包')
    args = parser.parse_args(argv)
    if args.target_count == 2 and args.mode == 'send' and (
            not TWO_GOAL_HARDWARE_READY or args.queued_work_cap_ms != TWO_GOAL_WORK_CAP_MS):
        parser.error('实机使用原两包预填共 32 ms、计算预算 16 ms；请移除 --queued-work-cap-ms，非零值仅允许离线研究')
    if args.target_count == 6 and args.mode == 'send' and not SIX_GOAL_HARDWARE_READY:
        parser.error('六目标实机准备尚未完成，请先完成完整离线及通讯回环验证')
    if args.target_count == 16 and args.mode == 'send' and not SIXTEEN_GOAL_HARDWARE_READY:
        parser.error('前十六目标实机准备尚未完成，请先完成完整离线及通讯回环验证')
    if args.target_count == 17 and args.mode == 'send' and not ALL_GOALS_HARDWARE_READY:
        parser.error('全目标实机准备尚未完成，请先完成完整离线及通讯回环验证')
    if args.queued_work_cap_ms and args.target_count != 2:
        parser.error('队列预算保护只允许双目标前缀')
    if args.mock_child and args.mode != 'mock':
        parser.error('--mock-child is only available for the loopback test')
    if args.mock_fault and args.mode != 'mock':
        parser.error('--mock-fault 仅允许 --mode mock')
    if args.mock_fifo is not None and args.mode != 'mock':
        parser.error('--mock-fifo 仅允许 --mode mock')
    if args.mode == 'mock' and not args.mock_child:
        # The loader reads LD_LIBRARY_PATH at process startup, before importing
        # the exact matching codec. This child can only listen on loopback.
        return subprocess.call([sys.executable, str(Path(__file__)),
            *(sys.argv[1:] if argv is None else argv), '--mock-child'], env=comm.runtime_environment(), cwd=REPO)
    binary = ensure_native()
    output_root = {1: 'c12b_first_goal', 2: 'c12b_first_two_goals', 6: 'c12b_first_six_goals',
                   16: 'c12b_first_sixteen_goals', 17: 'c12b_all_goals'}[args.target_count]
    output = (args.output_dir or REPO / 'example/python/output' / output_root /
              datetime.now().strftime('%Y%m%d_%H%M%S_%f')).resolve()
    output.mkdir(parents=True, exist_ok=False)
    if args.queued_work_cap_ms:
        _, session = prepare(output, args.target_count, args.queued_work_cap_ms)
    else:
        _, session = prepare(output, args.target_count)
    session['allow_queue_overruns']=not args.strict_work_budget and not args.queued_work_cap_ms
    server = rpc = None
    if args.mode == 'send':
        start, reset_path = reset_command(args.reset_log)
        web = comm.ReadOnlyWeb(comm.WEB)
        profile = comm.inspect(web, comm.IP)
        comm.check_model(profile, comm.MODEL)
        alarms = active_alarms(web)
        (output / 'startup_alarms.json').write_text(json.dumps(alarms, ensure_ascii=False, indent=2)+'\n')
        if alarms:
            raise ValueError('控制柜仍有活动报警；不启动轨迹模式')
        (output / 'hardware_profile.json').write_text(json.dumps(profile, ensure_ascii=False, indent=2)+'\n')
        observed, stamp, _, evidence = comm.stationary_feedback_start(web, purpose='MPC 起点命令核对')
        if max(abs(a-b) for a,b in zip(observed, start)) > math.radians(.01):
            raise ValueError('当前位置偏离成功复位命令超过 0.01°；请重新执行场景复位')
        session.update(transport='agilebot', controller_ip=comm.IP,
            initial_command_source='completed_scene_reset_command',
            reset_result_path=str(reset_path), reset_result_sha256=comm.sha(reset_path),
            revalidated_unix_s=stamp, rest_revalidation=evidence,
            hardware_profile_path=str(output / 'hardware_profile.json'),
            hardware_profile_sha256=comm.sha(output / 'hardware_profile.json'))
    elif args.mode == 'mock':
        spec = importlib.util.spec_from_file_location('microi_mpc', next((comm.PRODUCT_BUILD / 'product-install').glob('microi_mpc*.so')))
        codec = importlib.util.module_from_spec(spec);spec.loader.exec_module(codec)
        from mock_agilebot_controller import MockAgilebotController
        sys.path.insert(0, str(REPO / 'tests/offline'))
        from agilebot_mock_rpc import MockTrajectoryRpc
        server = MockAgilebotController(codec, fifo_size=args.mock_fifo or 16, compact_recording=True, connection_timeout_s=75,
                                       fault=args.mock_fault, fault_seq=2,tcp_no_delay=bool(args.queued_work_cap_ms)).start()
        rpc = MockTrajectoryRpc()
        if args.queued_work_cap_ms:
            rpc.fifo_size_callback = lambda value: setattr(server, 'fifo_size', value)
        # TCP connect can finish before the Python accept thread is scheduled.
        rpc.enter_ready = lambda: server.connection_ready.wait(.25)
        rpc.exit_ready = lambda: server.connection_ready.is_set() and (args.mock_fault == 'disconnect' or
                            (not server.connection_closed.is_set() and (server.stops > 0 or server.playback_complete())))
        session.update(transport='mock', controller_ip='127.0.0.1', tcp_port=server.port,
                       mock_use_rpc=True, rpc_port=rpc.port)
    (output / 'session.json').write_text(json.dumps(session, ensure_ascii=False, indent=2)+'\n')
    (output / 'build_identity.json').write_text(json.dumps({'entry_sha256': comm.sha(Path(__file__)),
        'helper': json.loads((BUILD / 'identity.json').read_text())}, indent=2)+'\n')
    command = [str(binary), str(output / 'request.json'), str(output / 'session.json'), str(output)]
    if args.mode == 'validate':command.append('--validate-only')
    names = ' → '.join(target['name'] for target in session['targets'])
    scales = motion_limit_scales(args.target_count)
    print(f"开环，前 {args.target_count} 个目标：{names}；N={args.horizon}／{args.horizon*16} ms；"
          f"MIR/MPC 限幅 v×{scales['velocity']:g}、a×{scales['acceleration']:g}、jerk×{scales['jerk']:g}；七路 RR1。", flush=True)
    if args.target_count > 1:
        print('每个目标满足命令静止条件后，从已提交的解析状态切换下一目标；中途不重连或复位。', flush=True)
    if args.target_count == 17:
        print('全目标组：正常 SCP 耗尽后按需恢复非线性净空；每次最多 4 次几何投影，仍为 30 mm 硬净空；不清除跨目标预测初值。', flush=True)
    if args.target_count == 16:
        print('前十六目标组：到 right_back_outside 停稳结束；最多 3 次有限回溯，不清除预测初值，环境净空验收仍为 30 mm。', flush=True)
    if args.queued_work_cap_ms:
        print(f'队列预算保护：FIFO 10 包、预填 8 包；仅成功 ACK 计入余量，准入要求覆盖 {args.queued_work_cap_ms} ms 计算及 25 ms 发送余量。', flush=True)
    else:
        print('原队列模式：预填两包 × 16 ms＝32 ms；标称计算预算 16 ms，不调整控制柜 FIFO 容量。', flush=True)
        if session['allow_queue_overruns']:
            print('仅在 ACK 队列余量支持时允许单次超过 16 ms；本轮截止随余量缩短，最大 32 ms，连续超时则停止。',flush=True)
    print('保留虚拟环境及自碰撞硬约束；只执行一次，停稳结束。日志：'+str(output), flush=True)
    launch = ['bash', str(REPO / 'build-deps/run_microimpc.sh'), 'env',
        'LD_LIBRARY_PATH='+comm.runtime_environment()['LD_LIBRARY_PATH'],
        'OMP_NUM_THREADS=1', 'OPENBLAS_NUM_THREADS=1', 'MKL_NUM_THREADS=1', *command]
    result = launch_native(launch, output)
    (output / 'launcher_result.json').write_text(json.dumps(result, indent=2)+'\n')
    try:
        raw = (output / 'result.json').read_bytes()
        (output / 'native_result.json').write_bytes(raw)
        data = json.loads(raw)
        if not isinstance(data, dict):
            raise ValueError('native result is not an object')
        data['native_result_sha256'] = comm.sha(output / 'native_result.json')
    except (OSError, ValueError) as error:
        # Still inspect the cabinet after a native crash/forced termination.
        data = {'schema':'microimpc.c12b-first-goal-result.v1', 'native_passed':False, 'passed':False,
                'prepared':False, 'tcp_opened':None, 'physical_arrival_verified':False,
                'failure':'native result unavailable: '+str(error)}
        result['returncode'] = result['returncode'] or 1
    if server is not None:
        if not data['tcp_opened']:server.close()
        error = None
        try:
            server.join()
        except (AssertionError, OSError) as e:
            error = str(e)
        finally:
            rpc.close()
        mock = {'queue_continuity': server.continuity_report(),
            'stops': server.stops, 'played_before_disconnect': server.played_before_disconnect,
            'received_packets': server.received_segments, 'acknowledged_packets': len(server.acknowledged),
            'rpc_requests': rpc.requests, 'fault': args.mock_fault, 'error': error, 'fifo_size': server.fifo_size,
            'mock_ack_tcp_no_delay': server.tcp_no_delay,
            'maximum_queue': server.max_queue}
        mock['passed'] = (error is None and data['passed'] and server.stops == 0 and
                          server.queue_gap_count == 0 and server.played_before_disconnect and
                          len(server.acknowledged) == server.received_segments - 1 and
                          rpc.requests == [rpc.TABLE, rpc.ENTER, *([rpc.FIFO] if args.queued_work_cap_ms else []), rpc.EXIT])
        (output / 'mock.json').write_text(json.dumps(mock, indent=2)+'\n')
        data['passed'] = bool(mock['passed'])
        if not mock['passed']:
            result['returncode'] = result['returncode'] or 1
            if not data.get('failure'):
                data['failure'] = 'loopback queue/RPC completion check failed'
    if args.mode == 'send':
        postcheck = hardware_postcheck(web, session['targets'][-1]['position'])
        (output / 'after_readonly.json').write_text(json.dumps(postcheck, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
        finalize_hardware_result(data, postcheck, result['returncode'])
        data['hardware_postcheck_sha256'] = comm.sha(output / 'after_readonly.json')
        if not data['passed']:
            result['returncode'] = result['returncode'] or 1
        if 'feedback_minus_goal_deg' in postcheck:
            print('结束反馈减目标（度）：',postcheck['feedback_minus_goal_deg'])
    if result['returncode']:
        data['passed'] = False
    data['entry_returncode'] = result['returncode']
    temporary = output / 'result.pending.json'
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    temporary.replace(output / 'result.json')
    summary={k:v for k,v in data.items() if k not in ('trace','wire','provider','query_realtime','cpu_residency','queue_budget')}
    if data.get('queue_budget',{}).get('enabled'):
        budget=data['queue_budget']
        summary['queue_budget']={k:v for k,v in budget.items() if k not in ('admissions','send_checks')}
        summary['queue_budget']['minimum_admission_headroom_ms']=min(
            (row['headroom_ms'] for row in budget['admissions']),default=None)
    trace=data.get('trace',[])
    if trace:
        summary['maximum_work_ms']=max(row['work_ms'] for row in trace)
        summary['maximum_ack_ms']=max(row['ack_ms'] for row in trace)
    print(json.dumps(summary,ensure_ascii=False,indent=2))
    return result['returncode']


if __name__ == '__main__':
    try:raise SystemExit(main())
    except (ValueError,KeyError,OSError,subprocess.CalledProcessError) as error:
        print('C12B 首目标准备未完成：'+str(error),file=sys.stderr);raise SystemExit(1)
