#!/usr/bin/env python3
"""C12B dangerous goals: explicit --mode prepares the spatial hardware task.

--mode validate/recording/mock/send uses the verified spatial 17+10 QP12
forecast-damping configuration.
Without --mode, the historical offline CLI below remains available for audits.

All goals retain their original direct MIR reference by default. Nearest-safe
stopping-point selection is available only through an explicit policy option.
Only accepted MPC cubics are simulated. Goal
error and TCP distance are diagnostics, without an acceptance threshold.
No hardware transport, enable, trajectory RPC or robot feedback is used.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import c12b_first_goal as original

comm = original.comm
REPO = comm.REPO
TASK = Path(__file__).with_name('c12b_dangerous_targets.json')
BUILD = REPO / 'build-deps/c12b-dangerous-goals/provider-native'


def load_task(path=TASK):
    task = json.loads(Path(path).read_text())
    base = json.loads(original.TASK.read_text())
    if task['start'] != base['start'] or task['targets'][:17] != base['targets']:
        raise ValueError('必须完整保留原 17 个目标、顺序和起点')
    if len(task['targets']) != 27:
        raise ValueError('任务必须包含原 17 个目标和新增 10 个危险目标')
    names = [t['name'] for t in task['targets']]
    points = [tuple(t['position']) for t in task['targets']]
    if len(set(names)) != 27 or len(set(points)) != 27:
        raise ValueError('目标名称和六轴目标构型不得重复')
    for target in task['targets'][17:]:
        if target.get('acceptance_mode') != 'safe_stop':
            raise ValueError('新增危险目标必须按持续安全停稳验收')
        q = target['position']
        if (not isinstance(q, list) or len(q) != 6 or
                any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in q)):
            raise ValueError('危险目标必须是六个有限关节角，单位 rad')
    validate_depth_schedule(task)
    return task


def validate_depth_schedule(task, endpoints=None):
    """Check the shallow-to-deep task declaration and optional fresh queries."""
    schedule = task['depth_schedule']
    distances = schedule['requested_distances_m']
    tolerance = schedule['calibration_tolerance_m']
    if (len(distances) != 10 or tolerance != 1e-6 or
            any(isinstance(d, bool) or not isinstance(d, (int, float)) or not math.isfinite(d)
                or d < -.050 or d >= .030 for d in distances) or
            any(a <= b for a, b in zip(distances, distances[1:])) or distances[-1] != -.050):
        raise ValueError('十个危险目标须由浅到深排列，最深为 -50 mm，标定误差最多 0.001 mm')
    if endpoints is not None and len(endpoints) != 10:
        raise ValueError('危险目标必须有十个独立几何查询结果')
    for i, (target, requested) in enumerate(zip(task['targets'][17:], distances)):
        distance = target['declared_original_environment_distance_m']
        if (not math.isfinite(distance) or not requested <= distance <= requested+tolerance or
                target['requested_original_environment_distance_m'] != requested):
            raise ValueError('危险目标的声明深度不符合标定档位')
        kind = 'inside_original_proxy' if distance < 0 else 'inside_clearance'
        if target['danger_kind'] != kind:
            raise ValueError('危险目标的类型与有符号距离不一致')
        if endpoints is not None:
            measured = endpoints[i]['original_environment_h_m']+.030
            if (not math.isfinite(measured) or not requested <= measured <= requested+tolerance or
                    abs(measured-distance) > 1e-9 or
                    abs(endpoints[i]['model_h_m']-target['declared_model_h_m']) > 1e-9):
                raise ValueError('新查询的危险目标深度与标定档位不一致')


def ensure_native():
    identity = comm.verify(comm.PRODUCT_BUILD)
    source = REPO / 'tools/c12b_dangerous_goals'
    archives = [comm.PRODUCT_BUILD/'native'/n for n in
                ('libexperimental_bspline_provider.a', 'external_bspline/libbspline_static.a',
                 'external_bspline/libbspline_shua.a')]
    inputs = {'product_sha256': identity['product_sha256'],
              'provider_inputs': identity['native_build_inputs'],
              'sources': {p.name: comm.sha(p) for p in source.iterdir() if p.is_file()},
              'archives': {str(p): comm.sha(p) for p in archives}}
    stamp, binary = BUILD/'identity.json', BUILD/'c12b_dangerous_goals'
    if stamp.exists() and binary.exists():
        saved = json.loads(stamp.read_text())
        if saved['inputs'] == inputs and saved['binary_sha256'] == comm.sha(binary):
            return binary
    command = ['bash', str(REPO/'build-deps/run_microimpc.sh')]
    subprocess.run(command+['cmake', '-S', str(source), '-B', str(BUILD), '-DCMAKE_BUILD_TYPE=Release',
        f'-Dmicroi_mpc_DIR={comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
        f'-DMICROI_MPC_VERIFIED_NATIVE={comm.PRODUCT_BUILD}/native',
        f'-DMICROI_MPC_HPIPM_ROOT={REPO}/build-deps/hpipm-modern/install'], cwd=REPO, check=True)
    subprocess.run(command+['cmake', '--build', str(BUILD), '-j2'], cwd=REPO, check=True)
    stamp.write_text(json.dumps({'inputs': inputs, 'binary_sha256': comm.sha(binary)}, indent=2)+'\n')
    return binary


def prepare(output, task, *, tail_only=False, geometry_samples=16, unsafe_policy='direct',
            stop_update_policy='once', original_geometry_policy='deferred'):
    base = output/'original17_preparation'
    base.mkdir()
    request, _ = original.prepare(base, 17)
    request.update(start=task['start'], targets=task['targets'], robot_transport='disabled',
                   runtime_profile='baseline', query_realtime_priority=0, cpu_residency=False,
                   capture_thread_scheduler=False, maximum_cycles_per_target=1000,
                   segment_samples=geometry_samples,
                   minimum_response_cycles=30, safe_stop_dwell_cycles=20,
                   safe_stop_drift_rad=.0001, near_stationary_cost_tolerance=.001,
                   hpipm_inset_tolerance_fraction=.01,
                   unsafe_goal_policy=unsafe_policy, nearest_stop_reserve_m=.0005,
                   stop_update_policy=stop_update_policy, original_geometry_policy=original_geometry_policy,
                   settle_velocity_rad_s=.0002, settle_acceleration_rad_s2=.001,
                   settle_position_rad=.0001, settle_cycles=5)
    if tail_only:
        request.update(start=task['targets'][16]['position'], targets=task['targets'][17:],
                       diagnostic_only=True)
    return request


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--targets', type=Path, default=TASK)
    parser.add_argument('--inspect-only', action='store_true', help='只验证目标危险性和资产，不求解轨迹')
    parser.add_argument('--tail-only', action='store_true', help='仅离线诊断新增十目标；不代表完整 27 目标通过')
    parser.add_argument('--unsafe-policy', choices=('nearest-safe-point','direct'), default='direct',
                        help='默认direct：MIR直达原目标，不选择最近安全点；nearest-safe-point显式启用选点')
    parser.add_argument('--stop-update', choices=('once','each-cycle'),default='once',
                        help='仅在nearest-safe-point策略下生效')
    parser.add_argument('--original-geometry', choices=('deferred','inline'),default='deferred',
                        help='默认在线仅球/场+SHUA，原凸几何在整段运行后审计；inline仅用于旧链路对照')
    parser.add_argument('--geometry-samples', type=int, choices=(4,8,16), default=16,
                        help='每个16ms预测段的几何采样数；默认16，即全预测时域1ms检查')
    parser.add_argument('--output-dir', type=Path)
    args = parser.parse_args(argv)
    task = load_task(args.targets)
    binary = ensure_native()
    output = (args.output_dir or REPO/'example/python/output/c12b_dangerous_goals'/
              datetime.now().strftime('%Y%m%d_%H%M%S_%f')).resolve()
    output.mkdir(parents=True, exist_ok=False)
    request = prepare(output, task, tail_only=args.tail_only, geometry_samples=args.geometry_samples,
                      unsafe_policy=args.unsafe_policy.replace('-','_'),
                      stop_update_policy=args.stop_update.replace('-','_'),
                      original_geometry_policy=args.original_geometry)
    request['inspect_only'] = args.inspect_only
    (output/'request.json').write_text(json.dumps(request, ensure_ascii=False, indent=2)+'\n')
    (output/'build_identity.json').write_text(json.dumps({'entry_sha256': comm.sha(Path(__file__)),
        'task_sha256': comm.sha(args.targets), 'original_task_sha256': comm.sha(original.TASK),
        'helper': json.loads((BUILD/'identity.json').read_text())}, indent=2)+'\n')
    print(f'仅仿真：N=32／512 ms，每段{args.geometry_samples}个几何采样，危险终点策略 {args.unsafe_policy}；v×0.5／a、jerk×1，环境30mm／自碰撞1mm。', flush=True)
    print('危险目标按持续20周期安全停稳验收；目标关节误差和末端距离仅记录，不设距离门槛。', flush=True)
    print('原几何策略：'+args.original_geometry+'；完整在线计时包括选点、MIR/MPC、模型验收及提交，证据保存和原凸几何审计单列。',flush=True)
    print('输出：'+str(output), flush=True)
    with (output/'native.log').open('w') as log:
        result = subprocess.run([str(binary), str(output/'request.json'), str(output)],
            env=comm.runtime_environment(), cwd=REPO, stdout=log, stderr=subprocess.STDOUT)
    report = json.loads((output/'result.json').read_text())
    if len(report.get('endpoint_geometry', [])) == len(request['targets']):
        validate_depth_schedule(task, report['endpoint_geometry'][-10:])
    print(json.dumps({k: report.get(k) for k in ('passed', 'cycles', 'robot_transport_opened', 'failure', 'dense_audit')},
                     ensure_ascii=False, indent=2))
    return result.returncode


if __name__ == '__main__':
    try:
        if any(x=='--mode' or x.startswith('--mode=') for x in sys.argv[1:]):
            # Explicit cabinet/validation entry. Legacy imported helpers and
            # the original offline CLI remain available to recorded audits.
            sys.path.insert(0,str(REPO/'tools'))
            from c12b_qp12_hardware import main as hardware_main
            raise SystemExit(hardware_main())
        raise SystemExit(main())
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as error:
        print('危险目标仿真未完成：'+str(error), file=sys.stderr)
        raise SystemExit(1)
