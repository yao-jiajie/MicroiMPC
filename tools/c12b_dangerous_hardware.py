#!/usr/bin/env python3
"""Prepare/run C12B spatial unsafe-goal MPC; all timed control stays in C++."""
import argparse
from datetime import datetime
import importlib.util
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'example/python'))
sys.path.insert(0,str(ROOT/'tools'))
import c12b_first_goal as first
from run_c12b_spatial_targets import BUILD as APPROVED_BUILD,TASK,DEFAULT_CASE,entry
from run_c12b_damping_latency import environment
from run_c12b_merit_qp20 import verify

BUILD=ROOT/'build-deps/c12b-dangerous-hardware-cache10'
CONTROLLER_CACHE_LOWER_LIMIT=10
REPORT=ROOT/'assets/environment_fields/c12b_proxy_30mm/spatial_dangerous_targets_validation.json'

def write(path,data):path.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')

def verify_runtime_assets(request):
    """Streaming hash checks only; no SciPy, decomposition or geometry audit."""
    def read(path):return json.loads(Path(path).read_text())
    def check(path,digest):
        value=hashlib.sha256()
        with Path(path).open('rb') as stream:
            for block in iter(lambda:stream.read(1024*1024),b''):value.update(block)
        if value.hexdigest()!=digest:raise ValueError('运行资产已改变：'+str(path))
    manifest_path=Path(request['manifest']);manifest=read(manifest_path)
    validation=read(manifest_path.parent/'binding_validation.json')
    if not validation['passed']:raise ValueError('球／场绑定尚未通过验证')
    check(manifest_path,validation['source_manifest_sha256'])
    model_path=ROOT/manifest['sphere_model'];check(model_path,manifest['sphere_model_sha256']);model=read(model_path)
    check(ROOT/model['arm_urdf'],model['arm_urdf_sha256']);check(ROOT/manifest['scene'],manifest['scene_sha256'])
    field_path=ROOT/manifest['cache_directory']/'field.json';check(field_path,manifest['field_metadata_sha256'])
    for key in ('tiled_controls','tile_metadata'):
        path=Path(request[key]);metadata=read(path)
        if (metadata.get('source_data_sha256',metadata.get('control_data_sha256'))!=manifest['control_data_sha256'] or
            metadata.get('source_metadata_sha256',metadata.get('field_metadata_sha256'))!=manifest['field_metadata_sha256']):
            raise ValueError('距离场查询加速数据与系数不匹配')
        check(path.parent/metadata['data_file'],metadata['data_sha256'])
    check(Path(request['reference_points_binary']),manifest['query_data_sha256'])
    if (Path(request['arm_urdf']).resolve()!=(ROOT/model['arm_urdf']).resolve() or
        Path(request['scene_dir']).resolve()!=(ROOT/manifest['scene']).parent.resolve()):
        raise ValueError('请求中的机器人或虚拟场景不匹配已核对资产')
    return manifest

def approved():
    task=entry.load_task(TASK);report=json.loads(REPORT.read_text())
    if not report.get('passed') or not report.get('audit_passed') or report['task']['sha256']!=entry.comm.sha(TASK):
        raise ValueError('新版27目标缺少匹配的离线通过记录')
    identity=verify(APPROVED_BUILD)
    if report['build_identity']['sha256']!=entry.comm.sha(APPROVED_BUILD/'identity.json'):
        raise ValueError('离线验证所用运行库已改变')
    request_path=DEFAULT_CASE/'request.json'
    reference=next(f for f in report['files'] if f['path']==str(request_path.relative_to(ROOT)))
    if entry.comm.sha(request_path)!=reference['sha256']:raise ValueError('已验证的请求配置已改变')
    # No replay of hundreds of thousands of original geometry queries here.
    # The matching task, immutable request, linked runtime and model bindings
    # are checked; historical trace/CSV audits remain separate.
    entry.comm.verify(entry.comm.PRODUCT_BUILD)
    request=json.loads(request_path.read_text())
    verify_runtime_assets(request)
    return task,request,identity

def ensure_native(approval=None):
    _,_,identity=approval if approval is not None else approved();source=ROOT/'tools/c12b_dangerous_hardware'
    files=[*source.iterdir(),ROOT/'tools/c12b_first_goal/main.cpp',
        ROOT/'tools/c12b_first_goal/stream_observer.h',ROOT/'tools/c12b_first_goal/acked_queue_guard.h',
        APPROVED_BUILD/'source/safe_stop.h',Path(__file__)]
    inputs={'sources':{str(p.relative_to(ROOT)):entry.comm.sha(p) for p in files if p.is_file()},
        'overlay_sha256':entry.comm.sha(ROOT/identity['runtime_overlay']/'libmicroi_mpc.so'),
        'product_sha256':identity['base_product_sha256']}
    binary=BUILD/'native/c12b_dangerous_hardware';stamp=BUILD/'identity.json'
    if stamp.exists() and binary.exists():
        saved=json.loads(stamp.read_text())
        if saved['inputs']==inputs and saved['binary_sha256']==entry.comm.sha(binary):return binary
    generated=BUILD/'support';generated.mkdir(parents=True,exist_ok=True)
    native=(ROOT/'tools/c12b_first_goal/main.cpp').read_text()
    body=native[native.index('    std::atomic<bool> cancelled'):native.index('    void run(const Json& request')]
    (generated/'hardware_support.h').write_text('#pragma once\nnamespace native_helpers {\n'+body+'}\n')
    # Enlarge bounded logging/queue counters for the longer task. No network,
    # ACK-admission, stop or clock formulas are changed.
    observer=(ROOT/'tools/c12b_first_goal/stream_observer.h').read_text().replace('4096','64000').replace('65536','1024000')
    observer=observer.replace('host lower estimate; no cabinet playback telemetry or clock-rate validation',
        'nominal host-time queue estimate; no cabinet playback telemetry or clock-rate validation')
    (generated/'stream_observer.h').write_text(observer)
    (generated/'acked_queue_guard.h').write_bytes((source/'acked_queue_guard.h').read_bytes())
    (generated/'safe_stop.h').write_bytes((APPROVED_BUILD/'source/safe_stop.h').read_bytes())
    with (BUILD/'build.log').open('w') as log:
        for command in (
            ['cmake','-S',str(source),'-B',str(BUILD/'native'),'-DCMAKE_BUILD_TYPE=Release',
             f'-Dmicroi_mpc_DIR={entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
             f'-DMICROI_MPC_VERIFIED_NATIVE={entry.comm.PRODUCT_BUILD}/native',
             f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install',
             f'-DVERIFIED_OVERLAY={ROOT/identity["runtime_overlay"]}',f'-DGENERATED_SUPPORT={generated}'],
            ['cmake','--build',str(BUILD/'native'),'-j2']):
            subprocess.run(['bash',str(ROOT/'build-deps/run_microimpc.sh')]+command,cwd=ROOT,
                stdout=log,stderr=subprocess.STDOUT,check=True)
    loaded=subprocess.check_output(['ldd',str(binary)],env=environment(ROOT/identity['runtime_overlay']),text=True)
    if str(ROOT/identity['runtime_overlay']/'libmicroi_mpc.so') not in loaded:
        raise ValueError('实机程序未链接已验证QP20运行库')
    write(stamp,{'inputs':inputs,'binary_sha256':entry.comm.sha(binary),
        'generated_sources':{str(p.relative_to(ROOT)):entry.comm.sha(p) for p in generated.iterdir()},
        'approved_build_identity_sha256':entry.comm.sha(APPROVED_BUILD/'identity.json')})
    return binary

def launch(command,output,env):
    with (output/'native.log').open('w') as log:
        child=subprocess.Popen(command,cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:return child.wait(timeout=1600)
        except (KeyboardInterrupt,subprocess.TimeoutExpired):
            for sig,seconds in ((signal.SIGINT,5),(signal.SIGTERM,2),(signal.SIGKILL,None)):
                if child.poll() is not None:break
                try:os.killpg(child.pid,sig);child.wait(timeout=seconds)
                except (ProcessLookupError,subprocess.TimeoutExpired):pass
            child.wait();return 130

def finalize_hardware_result(data,postcheck,native_returncode):
    # Observation of actual rest is independent of whether all goals completed.
    data['hardware_postcheck_passed']=bool(postcheck['passed'])
    data['physical_stop_verified']=bool(postcheck['passed'])
    data['task_completed']=bool(data.get('native_passed') and postcheck['passed'] and native_returncode==0 and not data.get('failure'))
    data['passed']=data['task_completed']
    if not postcheck['passed']:
        data['failure']='; '.join(filter(None,[data.get('failure'),*postcheck['errors']]))

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode',choices=('validate','recording','mock','send'),default='validate')
    p.add_argument('--target-count',type=int,choices=(1,17,18,27),default=27)
    p.add_argument('--reset-log',type=Path)
    p.add_argument('--output-dir',type=Path)
    p.add_argument('--mock-fault',choices=('drop_ack','disconnect'))
    p.add_argument('--mock-reject-cache','--mock-reject-fifo',dest='mock_reject_cache',action='store_true',help='仅回环：模拟拒绝通信缓存参数设置')
    p.add_argument('--mock-fifo',type=int,choices=(2,3,4,16,64),default=3,
        help='仅回环模型FIFO包数；不会修改控制柜FIFO')
    p.add_argument('--mock-child',action='store_true',help=argparse.SUPPRESS)
    a=p.parse_args(argv)
    if a.mock_fault and a.mode!='mock':p.error('--mock-fault仅允许回环测试')
    if a.mock_reject_cache and a.mode!='mock':p.error('--mock-reject-cache仅允许回环测试')
    approval=approved();task,request,identity=approval
    env=environment(ROOT/identity['runtime_overlay'])
    if a.mode=='mock' and not a.mock_child:
        return subprocess.call([sys.executable,str(Path(__file__)),*(sys.argv[1:] if argv is None else argv),'--mock-child'],cwd=ROOT,env=env)
    binary=ensure_native(approval)
    output=(a.output_dir or ROOT/'example/python/output/c12b_dangerous_goals'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')).resolve()
    output.mkdir(parents=True,exist_ok=False);write(output/'request.json',request)
    (output/'launcher_used.py').write_bytes(Path(__file__).read_bytes())
    session={'schema':'microimpc.c12b-dangerous-hardware.v1','transport':'recording','controller_ip':'',
        'target_count':a.target_count,'controller_cache_frames':CONTROLLER_CACHE_LOWER_LIMIT,
        'task_file':str(TASK),'task_sha256':entry.comm.sha(TASK),
        'approved_report_path':str(REPORT),'approved_report_sha256':entry.comm.sha(REPORT),
        'approved_request_path':str(DEFAULT_CASE/'request.json'),
        'approved_request_sha256':entry.comm.sha(DEFAULT_CASE/'request.json')}
    web=server=rpc=None
    if a.mode=='send':
        start,reset_path=first.reset_command(a.reset_log)
        web=entry.comm.ReadOnlyWeb(entry.comm.WEB);profile=entry.comm.inspect(web,entry.comm.IP)
        entry.comm.check_model(profile,entry.comm.MODEL)
        alarms=first.active_alarms(web);write(output/'startup_alarms.json',alarms)
        if alarms:raise ValueError('控制柜仍有活动报警')
        write(output/'hardware_profile.json',profile)
        observed,stamp,_,rest=entry.comm.stationary_feedback_start(web,purpose='MPC起点命令核对')
        if max(abs(a-b) for a,b in zip(observed,start))>math.radians(.01):
            raise ValueError('当前位置不符合已完成的复位命令，请先复位')
        session.update(transport='agilebot',controller_ip=entry.comm.IP,tcp_port=5604,
            initial_command_source='completed_scene_reset_command',revalidated_unix_s=stamp,rest_revalidation=rest,
            reset_result_path=str(reset_path),reset_result_sha256=entry.comm.sha(reset_path),
            hardware_profile_path=str(output/'hardware_profile.json'),hardware_profile_sha256=entry.comm.sha(output/'hardware_profile.json'))
    elif a.mode=='mock':
        spec=importlib.util.spec_from_file_location('microi_mpc',next((entry.comm.PRODUCT_BUILD/'product-install').glob('microi_mpc*.so')))
        codec=importlib.util.module_from_spec(spec);spec.loader.exec_module(codec)
        from mock_agilebot_controller import MockAgilebotController
        sys.path.insert(0,str(ROOT/'tests/offline'));from agilebot_mock_rpc import MockTrajectoryRpc
        server=MockAgilebotController(codec,fifo_size=a.mock_fifo,compact_recording=True,connection_timeout_s=700,
            fault=a.mock_fault,fault_seq=2).start()
        rpc=MockTrajectoryRpc(fifo_size_expected=CONTROLLER_CACHE_LOWER_LIMIT,reject_fifo=a.mock_reject_cache)
        cache_state={'value':3,'tcp_open_during_rpc':None} # explicit fixture state, not a hardware readback
        def configured(value):
            cache_state.update(value=value,tcp_open_during_rpc=server.connection_ready.is_set())
        rpc.fifo_size_callback=configured
        rpc.enter_ready=lambda:server.connection_ready.wait(.25)
        rpc.exit_ready=lambda:server.connection_ready.is_set() and (a.mock_fault=='disconnect' or
            (not server.connection_closed.is_set() and (server.stops>0 or server.playback_complete())))
        session.update(transport='mock',controller_ip='127.0.0.1',tcp_port=server.port,rpc_port=rpc.port,
            mock_fifo=a.mock_fifo)
    write(output/'session.json',session);write(output/'build_identity.json',json.loads((BUILD/'identity.json').read_text()))
    print(f'开环，前{a.target_count}目标；新版空间／姿态分布；N32／512ms，QP20，v×0.5／a、jerk×1。',flush=True)
    print('4N几何＋1ms运动限幅；危险目标持续200周期停稳；原凸代理审计独立离线进行。',flush=True)
    print('两包预填32ms；每次按ACK余量准入，单次最多32ms；余量不足或硬检查失败则停止。',flush=True)
    if a.mode in ('send','mock'):
        print(f'轨迹TCP连接前设置柜端缓存下限{CONTROLLER_CACHE_LOWER_LIMIT}；成功才进入模式。'
              '该参数不是播放包数；本机回环FIFO容量独立设置。',flush=True)
    print('余量按标称1ms时间轴估计，固定5ms工程裕度；无累计0.1%扣减，不是控制柜队列遥测。',flush=True)
    print('模式：'+a.mode+'；日志：'+str(output),flush=True)
    if a.mode=='send':
        print('完成发送后仍保留保守排空等待（约整条已发送轨迹时长），随后自动核对实际停点和报警。',flush=True)
    command=[str(binary),str(output/'request.json'),str(output/'session.json'),str(output)]
    if a.mode=='validate':command+=['--validate-only']
    code=launch(command,output,env)
    data=json.loads((output/'result.json').read_text());(output/'native_result.json').write_bytes((output/'result.json').read_bytes())
    if data.get('failure'):
        data['native_passed']=data['passed']=False
    if server is not None:
        error=None
        if not data.get('tcp_opened'):server.close()
        try:server.join()
        except (AssertionError,OSError) as e:error=str(e)
        finally:rpc.close()
        mock={'error':error,'stops':server.stops,'initial_fifo_size':a.mock_fifo,'fifo_size':server.fifo_size,
            'cache_requests':rpc.fifo_size_requests,'cache_rpc_rejected':a.mock_reject_cache,'cache_state':cache_state,
            'maximum_queue':server.max_queue,'received_packets':server.received_segments,
            'acknowledged_packets':len(server.acknowledged),'queue_continuity':server.continuity_report(),
            'played_before_disconnect':server.played_before_disconnect,'rpc_requests':rpc.requests}
        mock['passed']=bool(data.get('native_passed') and error is None and server.stops==0 and
            server.queue_gap_count==0 and server.played_before_disconnect and
            len(server.acknowledged)==server.received_segments-1 and
            rpc.requests==[rpc.TABLE,rpc.FIFO,rpc.ENTER,rpc.EXIT] and
            rpc.fifo_size_requests==[CONTROLLER_CACHE_LOWER_LIMIT] and
            cache_state=={'value':CONTROLLER_CACHE_LOWER_LIMIT,'tcp_open_during_rpc':False} and
            server.fifo_size==a.mock_fifo)
        write(output/'mock.json',mock);data['passed']=mock['passed']
    if web is not None:
        # The final commanded safe stop is the comparison point, never the
        # deliberately dangerous requested endpoint.
        final=data.get('final_state',{}).get('q',task['start'])
        post=first.hardware_postcheck(web,final);write(output/'after_readonly.json',post)
        finalize_hardware_result(data,post,code)
    if code:data['passed']=False
    write(output/'result.json',data)
    summary={k:v for k,v in data.items() if k not in ('trace','queue_budget','query_realtime','cpu_residency')}
    print(json.dumps(summary,ensure_ascii=False,indent=2),flush=True)
    return code or (0 if (data.get('prepared') if a.mode=='validate' else data.get('passed')) else 1)

if __name__=='__main__':
    try:raise SystemExit(main())
    except (ValueError,KeyError,OSError,subprocess.CalledProcessError) as e:
        print('C12B危险目标实机准备未完成：'+str(e),file=sys.stderr);raise SystemExit(1)
