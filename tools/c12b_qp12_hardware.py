#!/usr/bin/env python3
"""Cabinet preparation for the validated QP12 forecast-damping 17+10 task."""
import argparse
from datetime import datetime
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys

import c12b_dangerous_hardware as legacy

ROOT=legacy.ROOT
TASK=legacy.TASK
PROOF=ROOT/'assets/environment_fields/c12b_proxy_30mm/qp12_forecast_validation.json'
VERIFIED=ROOT/'build-deps/c12b-forecast-qp12-20261125'
BUILD=ROOT/'build-deps/c12b-dangerous-qp12-forecast-hardware'
OVERLAY=VERIFIED/'overlay'
read=lambda p:json.loads(Path(p).read_text())
sha=legacy.entry.comm.sha
write=legacy.write


def require(ok,message):
    if not ok:raise ValueError(message)


def approved():
    task,request,_=legacy.approved()
    proof=read(PROOF)
    require(proof['status']=='qp12_queued_task_passed' and
            proof['queued_trials']==proof['queued_trials_passed']==2 and
            proof['all_submitted_prefixes_match_bit_for_bit'], 'QP12缺少两轮匹配的原预算通过证据')
    identity=read(VERIFIED/'identity.json')
    for name in ('source/main.cpp','source/hpipm_solver.cpp','overlay/libmicroi_mpc.so',
                 'native/c12b_dangerous_hardware'):
        path=VERIFIED/name
        require(sha(path)==identity['files'][str(path.relative_to(ROOT))], 'QP12封存构建已改变：'+name)
    header=ROOT/'tools/c12b_tail_damping/prediction_damping.h'
    require(sha(header)==identity['files'][str(header.relative_to(ROOT))], '预测阻尼判据与验证构建不一致')
    original=None
    for trial in proof['trials']:
        case=ROOT/trial['case']
        require(case.parent==VERIFIED and trial['passed'] and trial['realtime_validation_passed'] and
                not trial['algorithm_only'] and trial['accepted_targets']==27, 'QP12试验不是完整原预算通过')
        require(sha(case/'result.json')==trial['result_sha256'], 'QP12命令证据已改变')
        audit=read(case/'audit.json')
        require(sha(case/'audit.json')==trial['audit_sha256'] and audit['audit_passed'] and
                audit['result_sha256']==trial['result_sha256'] and audit['effective_qp_cap']==12,
                'QP12运动及停稳审计不匹配')
        require(read(case/'request.json')==request, 'QP12与实机资产请求不一致')
        if 'original_geometry_audit' in trial:
            original=read(case/'original_audit.json')
            require(sha(case/'original_audit.json')==trial['original_geometry_audit']['sha256'] and
                    original['passed'] and original['source_result_sha256']==trial['result_sha256'] and
                    original['samples']==16*trial['cycles'], 'QP12原凸代理审计不完整')
    require(original is not None, 'QP12缺少原凸代理1 ms离线审计')
    return task,request,identity


def replace(source,old,new):
    require(source.count(old)==1,'QP12源代码锚点已改变：'+old[:70])
    return source.replace(old,new)


def driver_source(source):
    source=replace(source, '''        require(mode=="recording" && session.value("offline_tail_tuning",false) &&
            !session.contains("controller_ip") && !session.contains("tcp_port") && !session.contains("rpc_port"),
            "tail tuning is recording-only; hardware and loopback connections forbidden");''', '''        require(mode=="recording" || mode=="mock" || hardware,"unknown hardware transport");
        require(session.at("execution_profile")=="qp12_forecast_terminal_v1" &&
            session.at("qp_iteration_cap")==12 && session.at("initial_target_index")==0 &&
            session.at("algorithm_only")==false && session.at("store_forecasts")==false &&
            session.at("latency_initialization")=="original" &&
            session.at("dangerous_primal_checkpoint")==0 && session.at("forecast_eager_rows")==false &&
            session.at("damping_policy")=="terminal" && session.at("independent_terminal_provider")==true,
            "hardware requires the verified QP12 forecast configuration");
        const fs::path proof_path=session.at("forecast_report_path");
        require(sha(proof_path)==session.at("forecast_report_sha256"),"forecast approval report changed");
        const auto forecast_proof=read(proof_path);
        require(forecast_proof.at("status")=="qp12_queued_task_passed" &&
            forecast_proof.at("queued_trials")==2 && forecast_proof.at("queued_trials_passed")==2 &&
            forecast_proof.at("all_submitted_prefixes_match_bit_for_bit")==true,
            "forecast hardware configuration lacks complete offline evidence");''')
    source=replace(source, '''        require(std::isfinite(kw) && kw>=0 && kw<=.01 && std::isfinite(ka) && ka>0 && ka<=100 &&
            std::isfinite(kv) && kv>0 && kv<=1000,"invalid bounded damping trial");''',
        '        require(kw==.0002 && ka==20 && kv==100,"unverified hardware damping weights");')
    source=replace(source, '''const int count=session.at("target_count");require(count==18 || count==27 || (count==17 && session.value("initial_target_index",17)==0),"unsupported offline prefix");''',
        '''const int count=session.at("target_count");require(count==1 || count==17 || count==18 || count==27,"unsupported hardware prefix");
        require(start==joint(task.at("start")) && joint(session.at("initial_state").at("v"))==JointPosition{} &&
            joint(session.at("initial_state").at("a"))==JointPosition{},"hardware must begin at the accepted scene-reset rest command");''')
    source=replace(source, '        const bool algorithm_only=session.value("algorithm_only",false);',
        '        constexpr bool algorithm_only=false;')
    source=replace(source, '        const int qp_cap=session.value("qp_iteration_cap",16);',
        '        constexpr int qp_cap=12;')
    source=replace(source, '        const std::size_t initial_target_index=session.value("initial_target_index",17);',
        '        constexpr std::size_t initial_target_index=0;')
    source=replace(source, 'out["simulation_scope"]=initial_target_index==17?"tail from recorded q/v/a; local playback clock; no network":"scene-start prefix regression; local playback clock; no network";',
        'out["execution_profile"]="qp12_forecast_terminal_v1";out["execution_scope"]=mode=="agilebot"?"cabinet command-open-loop; virtual geometry":"local validation; no hardware connection";')
    return source


def ensure_native(approval=None):
    approval=approval or approved()
    source=VERIFIED/'source/main.cpp'
    dependencies=[Path(__file__),source,ROOT/'example/python/c12b_dangerous_goals.py',
                  ROOT/'tools/c12b_tail_damping/prediction_damping.h',
                  ROOT/'tools/c12b_dangerous_hardware/CMakeLists.txt',
                  ROOT/'tools/c12b_dangerous_hardware/queue_clock_checks.cpp',
                  ROOT/'tools/c12b_dangerous_goals/hardware_gate_stop_checks.cpp']
    support=legacy.BUILD/'support'
    for name in ('hardware_support.h','stream_observer.h','acked_queue_guard.h','safe_stop.h'):
        dependencies.append(support/name)
    inputs={'forecast_identity_sha256':sha(VERIFIED/'identity.json'),
            'forecast_report_sha256':sha(PROOF),'overlay_sha256':sha(OVERLAY/'libmicroi_mpc.so'),
            'sources':{str(p.relative_to(ROOT)):sha(p) for p in dependencies}}
    stamp=BUILD/'identity.json';binary=BUILD/'native/c12b_dangerous_hardware'
    if stamp.exists() and binary.exists():
        saved=read(stamp)
        if saved['inputs']==inputs and saved['binary_sha256']==sha(binary):return binary
    generated=BUILD/'source';generated.mkdir(parents=True,exist_ok=True)
    (generated/'main.cpp').write_text(driver_source(source.read_text()))
    generated_support=BUILD/'support';generated_support.mkdir(exist_ok=True)
    for name in ('hardware_support.h','stream_observer.h','acked_queue_guard.h','safe_stop.h'):
        (generated_support/name).write_bytes((support/name).read_bytes())
    cmake=(ROOT/'tools/c12b_dangerous_hardware/CMakeLists.txt').read_text()
    for old,new in [('../environment_bspline',str(ROOT/'tools/environment_bspline')),
                    ('../c12b_stop_regularization',str(ROOT/'tools/c12b_stop_regularization')),
                    ('../c12b_dangerous_goals',str(ROOT/'tools/c12b_dangerous_goals')),
                    ('queue_clock_checks.cpp',str(ROOT/'tools/c12b_dangerous_hardware/queue_clock_checks.cpp'))]:
        cmake=cmake.replace(old,new)
    cmake+=f'\ntarget_include_directories(c12b_dangerous_hardware PRIVATE "{ROOT}/tools/c12b_tail_damping")\n'
    (generated/'CMakeLists.txt').write_text(cmake)
    with (BUILD/'build.log').open('w') as log:
        for command in [
            ['cmake','-S',str(generated),'-B',str(BUILD/'native'),'-DCMAKE_BUILD_TYPE=Release',
             f'-Dmicroi_mpc_DIR={legacy.entry.comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
             f'-DMICROI_MPC_VERIFIED_NATIVE={legacy.entry.comm.PRODUCT_BUILD}/native',
             f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install',
             f'-DVERIFIED_OVERLAY={OVERLAY}',f'-DGENERATED_SUPPORT={generated_support}'],
            ['cmake','--build',str(BUILD/'native'),'-j2'],
            ['ctest','--test-dir',str(BUILD/'native'),'--output-on-failure']]:
            subprocess.run(['bash',str(ROOT/'build-deps/run_microimpc.sh')]+command,cwd=ROOT,
                           stdout=log,stderr=subprocess.STDOUT,check=True)
    loaded=subprocess.check_output(['ldd',str(binary)],env=legacy.environment(OVERLAY),text=True)
    require(str(OVERLAY/'libmicroi_mpc.so') in loaded,'新入口没有加载已验证QP12动态代价库')
    write(stamp,{'inputs':inputs,'binary_sha256':sha(binary),
                'generated_sources':{str(p.relative_to(ROOT)):sha(p) for p in generated.iterdir()},
                'linked_overlay':str(OVERLAY),'hardware_motion_started':False})
    return binary


def main(argv=None):
    argv=list(sys.argv[1:] if argv is None else argv)
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode',choices=['validate','recording','mock','send'],default='validate')
    p.add_argument('--target-count',type=int,choices=[1,17,18,27],default=27)
    p.add_argument('--reset-log',type=Path)
    p.add_argument('--output-dir',type=Path)
    p.add_argument('--mock-fault',choices=['drop_ack','disconnect'])
    p.add_argument('--mock-reject-cache',action='store_true')
    p.add_argument('--mock-fifo',type=int,choices=[2,3,4,16,64],default=3)
    p.add_argument('--mock-child',action='store_true',help=argparse.SUPPRESS)
    a=p.parse_args(argv)
    if (a.mock_fault or a.mock_reject_cache) and a.mode!='mock':p.error('故障注入仅允许mock')
    approval=approved();task,request,_=approval;env=legacy.environment(OVERLAY)
    if a.mode=='mock' and not a.mock_child:
        return subprocess.call([sys.executable,str(Path(__file__)),*argv,'--mock-child'],cwd=ROOT,env=env)
    binary=ensure_native(approval)
    output=(a.output_dir or ROOT/'example/python/output/c12b_dangerous_goals'/
            datetime.now().strftime('%Y%m%d_%H%M%S_%f')).resolve()
    output.mkdir(parents=True,exist_ok=False);write(output/'request.json',request)
    (output/'launcher_used.py').write_bytes(Path(__file__).read_bytes())
    session={'schema':'microimpc.c12b-dangerous-hardware.v1','transport':'recording',
        'target_count':a.target_count,'controller_cache_frames':10,
        'task_file':str(TASK),'task_sha256':sha(TASK),
        'approved_report_path':str(legacy.REPORT),'approved_report_sha256':sha(legacy.REPORT),
        'approved_request_path':str(legacy.DEFAULT_CASE/'request.json'),
        'approved_request_sha256':sha(legacy.DEFAULT_CASE/'request.json'),
        'forecast_report_path':str(PROOF),'forecast_report_sha256':sha(PROOF),
        'execution_profile':'qp12_forecast_terminal_v1','qp_iteration_cap':12,
        'initial_target_index':0,'initial_state':{'q':task['start'],'v':[0.]*6,'a':[0.]*6},
        'algorithm_only':False,'store_forecasts':False,'latency_initialization':'original',
        'dangerous_primal_checkpoint':0,'forecast_eager_rows':False,
        'damping_policy':'terminal','independent_terminal_provider':True,
        'tail_damping_cost':{'weight':.0002,'acceleration_gain':20.,'velocity_gain':100.},
        'terminal_release_on_progress':False}
    web=server=rpc=None
    if a.mode=='send':
        start,reset_path=legacy.first.reset_command(a.reset_log)
        web=legacy.entry.comm.ReadOnlyWeb(legacy.entry.comm.WEB)
        profile=legacy.entry.comm.inspect(web,legacy.entry.comm.IP)
        legacy.entry.comm.check_model(profile,legacy.entry.comm.MODEL)
        alarms=legacy.first.active_alarms(web);write(output/'startup_alarms.json',alarms)
        require(not alarms,'控制柜仍有活动报警')
        write(output/'hardware_profile.json',profile)
        observed,stamp,_,rest=legacy.entry.comm.stationary_feedback_start(web,purpose='QP12 MPC起点命令核对')
        require(max(abs(x-y) for x,y in zip(observed,start))<=math.radians(.01),
                '当前位置不符合已完成的复位命令，请先运行c12b_reset.py')
        session.update(transport='agilebot',controller_ip=legacy.entry.comm.IP,tcp_port=5604,
            initial_command_source='completed_scene_reset_command',revalidated_unix_s=stamp,rest_revalidation=rest,
            reset_result_path=str(reset_path),reset_result_sha256=sha(reset_path),
            hardware_profile_path=str(output/'hardware_profile.json'),hardware_profile_sha256=sha(output/'hardware_profile.json'))
    elif a.mode=='mock':
        spec=importlib.util.spec_from_file_location('microi_mpc',next((legacy.entry.comm.PRODUCT_BUILD/'product-install').glob('microi_mpc*.so')))
        codec=importlib.util.module_from_spec(spec);spec.loader.exec_module(codec)
        from mock_agilebot_controller import MockAgilebotController
        sys.path.insert(0,str(ROOT/'tests/offline'));from agilebot_mock_rpc import MockTrajectoryRpc
        server=MockAgilebotController(codec,fifo_size=a.mock_fifo,compact_recording=True,connection_timeout_s=700,
            fault=a.mock_fault,fault_seq=2).start()
        rpc=MockTrajectoryRpc(fifo_size_expected=10,reject_fifo=a.mock_reject_cache)
        cache_state={'value':3,'tcp_open_during_rpc':None}
        def configured(value):cache_state.update(value=value,tcp_open_during_rpc=server.connection_ready.is_set())
        rpc.fifo_size_callback=configured;rpc.enter_ready=lambda:server.connection_ready.wait(.25)
        rpc.exit_ready=lambda:server.connection_ready.is_set() and (a.mock_fault=='disconnect' or
            (not server.connection_closed.is_set() and (server.stops>0 or server.playback_complete())))
        session.update(transport='mock',controller_ip='127.0.0.1',tcp_port=server.port,rpc_port=rpc.port,mock_fifo=a.mock_fifo)
    write(output/'session.json',session);write(output/'build_identity.json',read(BUILD/'identity.json'))
    print(f'开环，前{a.target_count}目标；QP12，N32／512ms；v×0.5／a、jerk×1，七路RR1。',flush=True)
    print('预测趋势触发阻尼，16周期从0升至0.0002；前17附加权重为0，目标仍为原MIR direct。',flush=True)
    print('4N完整几何＋1ms运动及连续限幅；危险目标持续200周期停稳。',flush=True)
    print('两包预填；逐包ACK20ms，按余量允许工作最多32ms；柜端缓存下限10，不映射为FIFO包数。',flush=True)
    print('仅使用虚拟工位；完整预测归档和细分系统计时关闭。模式：'+a.mode+'；日志：'+str(output),flush=True)
    if a.mode=='send':print('完成后保留原保守排空等待，再核对最终安全停点、静止反馈及报警。',flush=True)
    command=[str(binary),str(output/'request.json'),str(output/'session.json'),str(output)]
    if a.mode=='validate':command+=['--validate-only']
    code=legacy.launch(command,output,env)
    data=read(output/'result.json');(output/'native_result.json').write_bytes((output/'result.json').read_bytes())
    if data.get('failure'):data['native_passed']=data['passed']=False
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
            rpc.requests==[rpc.TABLE,rpc.FIFO,rpc.ENTER,rpc.EXIT] and rpc.fifo_size_requests==[10] and
            cache_state=={'value':10,'tcp_open_during_rpc':False} and server.fifo_size==a.mock_fifo)
        write(output/'mock.json',mock);data['passed']=mock['passed']
    if web is not None:
        final=data.get('final_state',{}).get('q',task['start'])
        post=legacy.first.hardware_postcheck(web,final);write(output/'after_readonly.json',post)
        legacy.finalize_hardware_result(data,post,code)
    if code:data['passed']=False
    write(output/'result.json',data)
    summary={k:v for k,v in data.items() if k not in ('trace','queue_budget','query_realtime','cpu_residency',
        'forecast_damping_trace','terminal_trace','terminal_policy')}
    summary['maximum_work_ms']=max((t['work_ms'] for t in data.get('trace',[])),default=None)
    print(json.dumps(summary,ensure_ascii=False,indent=2),flush=True)
    return code or (0 if (data.get('prepared') if a.mode=='validate' else data.get('passed')) else 1)


if __name__=='__main__':
    try:raise SystemExit(main())
    except (ValueError,KeyError,OSError,subprocess.CalledProcessError) as error:
        print('QP12实机准备未完成：'+str(error),file=sys.stderr);raise SystemExit(1)
