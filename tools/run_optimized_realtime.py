#!/usr/bin/env python3
"""Prepare the working_set8 C++ sender for real-arm / virtual-obstacle tests.

Session files provide the initial accepted command and every target explicitly.
Python only verifies/builds/configures; it does not execute the send loop.
"""
import argparse
import json
import os
import signal
from pathlib import Path
import subprocess
import sys

from optimized_realtime_build import BUILD, REPO, sha, verify


def run_native(command, cwd):
    """Forward cancellation to the owned sender group and reap it."""
    child = subprocess.Popen(command, cwd=cwd, start_new_session=True)
    cancelled = forced = False
    try:
        code = child.wait()
    except KeyboardInterrupt:
        cancelled = True
        for sig, grace in ((signal.SIGINT, 5), (signal.SIGTERM, 2), (signal.SIGKILL, None)):
            if child.poll() is not None:
                break
            if sig != signal.SIGINT:
                forced = True
            try:
                os.killpg(child.pid, sig)
            except ProcessLookupError:
                break
            try:
                child.wait(timeout=grace)
                break
            except subprocess.TimeoutExpired:
                pass
        child.wait()
        code = 130
    return {'returncode': code, 'cancelled': cancelled, 'forced_termination': forced}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, required=True)
    parser.add_argument('--asset-dir', type=Path, default=REPO/'assets/environment_fields/c12a_frame_30mm')
    parser.add_argument('--output-dir', type=Path, help='defaults to BUILD_DIRECTORY/session')
    parser.add_argument('--validate-only', action='store_true')
    feedback_mode = parser.add_mutually_exclusive_group()
    feedback_mode.add_argument('--closed-loop', action='store_true', help='experimental mock-only joint feedback MPC')
    feedback_mode.add_argument('--observe-feedback', action='store_true', help='observe feedback without changing the command optimizer')
    parser.add_argument('--servo-model', type=Path, help='explicit identified first-order servo model JSON')
    parser.add_argument('--build', action='store_true')
    parser.add_argument('--build-dir', type=Path, default=BUILD,
                        help='matching product-install/native build directory')
    parser.add_argument('--profile', choices=('baseline','low-latency'), default='baseline',
                        help='explicit four-lane/checkpoint/RR1/native residency profile, including agilebot mode')
    parser.add_argument('--segment-samples',type=int,choices=(4,8,16),default=4,
                        help='geometry samples per segment; eight/sixteen are recording/mock only')
    parser.add_argument('--validation-bounds', action='store_true',
                        help='use complete conservative bounds for clearance-only candidate checks')
    parser.add_argument('--query-workers', type=int,
                        help='defaults to seven for baseline, four for low-latency')
    parser.add_argument('--query-cpus', help='one distinct allowed CPU per geometry lane, final number for the caller')
    parser.add_argument('--query-hedge-us',type=int,default=0,
                        help='virtual experiment: complete delayed poses again after 50..5000 us; zero keeps synchronous queries')
    parser.add_argument('--compact-self-keys',action='store_true',
                        help='use short, equivalent identities for the fixed C12A SHUA body pairs')
    parser.add_argument('--query-realtime',action='store_true',
                        help='request own RR1 through RealtimeKit; mock or explicit low-latency profile')
    parser.add_argument('--qp-max-iterations',type=int,choices=(7,8),default=8,
                        help='virtual bounded-IPM experiment; hardware retains eight')
    parser.add_argument('--qp-repair-iterations',type=int,choices=(32,64,96,128),default=32)
    parser.add_argument('--capped-hessian-repair',action='store_true',
                        help='use the objective Hessian metric also for capped tracking-QP recovery')
    parser.add_argument('--full-candidate-rows',action='store_true',
                        help='virtual only: compute full gradient rows during every candidate query')
    parser.add_argument('--candidate-rows-below-mm',type=float,
                        help='virtual only: compute candidate gradient rows when the fresh full-batch margin is below 0..30 mm')
    parser.add_argument('--geometry-backoff-mm',type=float,default=0,
                        help='virtual only: additional 0..1 mm affine-QP clearance inset; nonlinear checks unchanged')
    parser.add_argument('--qp-primal-check-after',type=int,
                        help='zero for baseline; four for explicit low-latency profile')
    parser.add_argument('--geometry-projection-iterations',type=int,choices=(0,16,32,64,128),
                        help='zero for baseline; sixteen for explicit low-latency profile')
    parser.add_argument('--column-repair-scan', action='store_true',
                        help='scan hard rows by contiguous columns during bounded QP repair')
    parser.add_argument('--self-motion-certificate', action='store_true',
                        help='use complete per-link motion bounds for positive self-clearance validation')
    parser.add_argument('--environment-motion-certificate', action='store_true',
                        help='use audited field-gradient bounds for positive per-link environment validation')
    args = parser.parse_args()
    profile_path = REPO/'config/virtual_realtime_low_latency_native.json'
    profile = json.loads(profile_path.read_text()) if args.profile == 'low-latency' else {}
    for name, default, selected in (('query_workers',7,4), ('qp_primal_check_after',0,4),
                                    ('geometry_projection_iterations',0,16)):
        value = getattr(args,name)
        if profile and value is not None and value != selected:
            parser.error('--profile low-latency requires '+name+'='+str(selected))
        setattr(args,name, selected if profile else default if value is None else value)
    if profile:
        if args.qp_max_iterations != 8 or args.qp_repair_iterations != 32:
            parser.error('low-latency requires eight QP iterations and 32 repair iterations')
        if args.query_cpus is None:
            args.query_cpus = ','.join(map(str,profile['query_affinity_cpus']))
        args.query_realtime = args.column_repair_scan = True
        args.self_motion_certificate = args.environment_motion_certificate = True
    if not 1 <= args.query_workers <= 8:
        parser.error('--query-workers must be in 1..8')
    if args.candidate_rows_below_mm is not None and not 0<=args.candidate_rows_below_mm<=30:
        parser.error('--candidate-rows-below-mm requires 0..30 mm')
    if not 0<=args.geometry_backoff_mm<=1:
        parser.error('--geometry-backoff-mm requires 0..1 mm')
    if not 0<=args.qp_primal_check_after<args.qp_max_iterations:
        parser.error('--qp-primal-check-after must be zero or precede --qp-max-iterations')
    if args.query_hedge_us and (not 50 <= args.query_hedge_us <= 5000 or args.query_workers < 2):
        parser.error('--query-hedge-us requires 50..5000 us and at least two geometry lanes')
    build = args.build_dir.resolve()
    query_cpus = None
    if args.query_cpus is not None:
        try:
            query_cpus = [int(value) for value in args.query_cpus.split(',')]
        except ValueError:
            parser.error('--query-cpus needs comma-separated CPU numbers')
        if len(query_cpus) != args.query_workers or len(set(query_cpus)) != args.query_workers or not set(query_cpus) <= os.sched_getaffinity(0):
            parser.error('--query-cpus needs one distinct allowed CPU per geometry lane')
    if args.build:
        subprocess.run(['bash', str(REPO/'tools/build_optimized_realtime.sh'), str(build)], cwd=REPO, check=True)
    identity = verify(build)
    session = json.loads(args.session.read_text())
    if session.get('schema') != 'microimpc.virtual-realtime-session.v1' or session.get('environment_mode') != 'virtual':
        raise ValueError('use a virtual-realtime session; see config/virtual_realtime_session.json.example')
    # Reuse joint validation; do not use the offline example's start/goals.
    from run_optimized_sequence import joint
    initial = joint(session['initial_command_rad'], 'initial accepted command')
    targets = session.get('targets')
    if not isinstance(targets, list) or not targets:
        raise ValueError('provide explicit targets in the session file')
    for target in targets:
        joint(target['position'], 'target')
    output = (args.output_dir or build/'session').resolve()
    output.mkdir(parents=True, exist_ok=True)
    goals_file = output/'targets.json'
    goals_file.write_text(json.dumps({'start': initial, 'targets': targets,
        'settle_position_rad': 1e-4, 'settle_velocity_rad_s': 2e-4,
        'settle_acceleration_rad_s2': 1e-3, 'settle_cycles': 5}, allow_nan=False, indent=2)+'\n')
    product = build/'product-install'
    hpipm = REPO/'build-deps/hpipm-modern/install'
    subprocess.run([sys.executable, str(REPO/'tools/run_optimized_sequence.py'), '--qp-profile', 'working_set8',
        '--targets', str(goals_file), '--asset-dir', str(args.asset_dir.resolve()), '--prepare-only', '--skip-build',
        '--product-prefix', str(product), '--native-dir', str(build/'native'),
        '--hpipm-prefix', str(hpipm), '--output-dir', str(output)], cwd=REPO, check=True)
    request_path = output/'request.json'
    request = json.loads(request_path.read_text())
    request.update(profile)
    request['runtime_profile'] = 'low_latency' if profile else 'baseline'
    request['segment_samples'] = args.segment_samples
    if args.closed_loop or args.observe_feedback:
        if args.servo_model is None:
            raise ValueError('feedback mode requires --servo-model')
        if session.get('transport') != 'mock':
            raise ValueError('feedback experiment currently requires mock transport')
        model = json.loads(args.servo_model.read_text())
        if model.get('schema') != 'microimpc.servo-model.v1':
            raise ValueError('unsupported servo model schema')
        request['feedback_control'] = dict(model, mode='closed_loop' if args.closed_loop else 'observe')
        request['feedback_control']['source_sha256'] = sha(args.servo_model)
    elif args.servo_model is not None:
        raise ValueError('--servo-model requires a feedback mode')
    request['query_workers'] = args.query_workers
    request['max_solver_iterations'] = args.qp_max_iterations
    request['hpipm_primal_polish_iterations'] = args.qp_repair_iterations
    request['hpipm_geometry_backoff_m'] = args.geometry_backoff_mm*.001
    request['hpipm_primal_check_after'] = args.qp_primal_check_after
    request['correction_projection_iterations'] = args.geometry_projection_iterations
    if args.capped_hessian_repair:
        request['hpipm_capped_hessian_repair'] = True
    if args.full_candidate_rows:
        request['clearance_validation'] = False
    if args.candidate_rows_below_mm is not None:
        request['candidate_rows_below_m'] = args.candidate_rows_below_mm*.001
    if args.query_hedge_us:
        request['query_hedge_us'] = args.query_hedge_us
    if args.compact_self_keys:
        request['compact_self_keys'] = True
    if args.query_realtime:
        request['query_realtime_priority'] = 1
    if args.validation_bounds:
        request.update(environment_validation_bound=True, self_validation_bound=True)
    if query_cpus is not None:
        request.update(query_affinity_cpus=query_cpus, capture_thread_scheduler=True)
    if args.column_repair_scan:
        request['hpipm_column_repair_scan'] = True
    if args.self_motion_certificate:
        request['self_motion_certificate'] = True
    if args.environment_motion_certificate:
        request['environment_motion_certificate'] = True
    if session.get('transport') == 'agilebot':
        from agilebot_model_check import capture_for_session
        capture_for_session(session, request['arm_urdf'], output/'hardware_profile.json')
    request_path.write_text(json.dumps(request, allow_nan=False, indent=2)+'\n')
    session['output_json'] = str(output/'result.json')
    resolved = output/'session.json'
    resolved.write_text(json.dumps(session, allow_nan=False, indent=2)+'\n')
    command = ['bash', str(REPO/'build-deps/run_microimpc.sh'), 'env',
        'OMP_NUM_THREADS=1','OPENBLAS_NUM_THREADS=1','MKL_NUM_THREADS=1',
        'LD_LIBRARY_PATH='+':'.join([str(product/'lib'), str(hpipm/'lib'),
            str(REPO/'build-deps/sdk-20261014/usr/local/lib'), str(REPO/'build-deps/sdk-20261014/usr/lib'),
            str(REPO/'build-deps/install/lib')]),
        str(build/'native/run_optimized_realtime'), str(output/'request.json'), str(resolved)]
    if args.validate_only:
        command.append('--validate-only')
    (output/'result.json').unlink(missing_ok=True)
    launch = run_native(command, REPO)
    (output/'launcher_result.json').write_text(json.dumps(launch,indent=2)+'\n')
    if (output/'result.json').is_file():
        result = json.loads((output/'result.json').read_text())
        (output/'report.json').write_text(json.dumps({'result': result, 'build': identity,
            'source_session': str(args.session.resolve()), 'source_session_sha256': sha(args.session),
            'request_sha256': sha(output/'request.json'),
            'runtime_profile': request['runtime_profile'], 'launcher': launch,
            'profile_sha256': sha(profile_path) if profile else None,
            'runtime_environment': {'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1'},
            'timing_scope': 'C++ prepare/fill/gates/send/ACK/commit/callback; static VIRTUAL obstacle constraints'},
            allow_nan=False, indent=2)+'\n')
        if result.get('failure'):
            print('Session rejected: '+result['failure'], file=sys.stderr)
    return launch['returncode']


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as error:
        print(f'Realtime preparation error: {error}', file=sys.stderr)
        raise SystemExit(1)
