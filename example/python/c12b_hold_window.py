#!/usr/bin/env python3
"""Independent C12B static hold: two startup packets, at most three unacknowledged.

Default validates locally. --mode send is operator-run; it never moves to a
goal, changes FIFO parameters, clears alarms or enables the cabinet.
"""
import argparse
from datetime import datetime
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'example/python'))
sys.path.insert(0,str(ROOT/'tools'))
import c12b_comm_test as comm
import c12b_first_goal as first

BUILD=ROOT/'build-deps/c12b-hold-window'


def write(path,data):
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def ensure_native():
    product=comm.verify(comm.PRODUCT_BUILD)
    paths=[ROOT/'tools/c12b_ack_replay'/name for name in
           ('CMakeLists.txt','cabinet_error.patch','hold_window.cpp')]
    paths += [ROOT/'tools/agilebot_comm/main.cpp',ROOT/'src/transport/agilebot_client.cpp',
              ROOT/'include/microi_mpc/transport/agilebot_client.h',Path(__file__)]
    inputs={'sources':{str(p.relative_to(ROOT)):comm.sha(p) for p in paths},
            'product_sha256':product['product_sha256'],'public_headers':product['native_build_inputs']['public_headers']}
    binary=BUILD/'native/c12b_hold_window';stamp=BUILD/'identity.json'
    if stamp.exists() and binary.exists():
        saved=json.loads(stamp.read_text())
        if saved['inputs']==inputs and saved['binary_sha256']==comm.sha(binary):return binary
    BUILD.mkdir(parents=True,exist_ok=True)
    commands=[['cmake','-S',str(ROOT/'tools/c12b_ack_replay'),'-B',str(BUILD/'native'),'-DCMAKE_BUILD_TYPE=Release',
               f'-Dmicroi_mpc_DIR={comm.PRODUCT_BUILD}/product-install/lib/cmake/microi_mpc',
               f'-DMICROI_MPC_HPIPM_ROOT={ROOT}/build-deps/hpipm-modern/install'],
              ['cmake','--build',str(BUILD/'native'),'--target','c12b_hold_window','-j2']]
    with (BUILD/'build.log').open('w') as log:
        for command in commands:
            subprocess.run(['bash',str(ROOT/'build-deps/run_microimpc.sh'),*command],cwd=ROOT,
                           stdout=log,stderr=subprocess.STDOUT,check=True)
    write(stamp,{'inputs':inputs,'binary_sha256':comm.sha(binary),
                'generated_header_sha256':comm.sha(BUILD/'native/support/microi_mpc/transport/agilebot_client.h'),
                'generated_client_sha256':comm.sha(BUILD/'native/window_client.cpp')})
    return binary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode',choices=('validate','mock','send'),default='validate')
    p.add_argument('--ack-policy',choices=('packet20','progress20','observe'),default='packet20',
                   help='packet20: 单包20 ms；progress20: 有界推进；observe: 仅1.008 s静止诊断，ACK年龄及数量不阻塞发送，异常回复/断连仍退出')
    p.add_argument('--mock-profile',choices=('immediate','captured','serial16','delayed80','late_ack','drop_ack','drop_one_ack','wrong_ack','controller_error','disconnect'),default='captured')
    p.add_argument('--output-dir',type=Path)
    p.add_argument('--mock-child',action='store_true',help=argparse.SUPPRESS)
    a=p.parse_args(argv)
    if a.mode=='mock' and not a.mock_child:
        env=comm.runtime_environment();env['PYTHONPATH']=str(comm.PRODUCT_BUILD/'product-install')
        return subprocess.call([sys.executable,str(Path(__file__)),*(sys.argv[1:] if argv is None else argv),'--mock-child'],cwd=ROOT,env=env)
    binary=ensure_native()
    output=(a.output_dir or ROOT/'example/python/output/c12b_hold_window'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')).resolve()
    output.mkdir(parents=True,exist_ok=False)
    q=json.loads((ROOT/'example/python/c12b_targets.json').read_text())['start']
    request={'schema':'microimpc.agilebot-comm-request.v1','operation':'hold','transport':'validate',
             'urdf':str(comm.MODEL),'start_rad':q,'controller_ip':'','tcp_port':5604,'command_source':'offline_synthetic',
             'ack_policy':a.ack_policy}
    server=rpc=web=None
    if a.mode=='send':
        web=comm.ReadOnlyWeb(comm.WEB);profile=comm.inspect(web,comm.IP)
        comm.check_model(profile,comm.MODEL);write(output/'hardware_profile.json',profile)
        alarms=first.active_alarms(web);write(output/'startup_alarms.json',alarms)
        if alarms:raise ValueError('控制柜有活动报警，未发送')
        q,observed,control,evidence=comm.stationary_feedback_start(web,purpose='独立固定节拍保持诊断')
        request.update(transport='agilebot',controller_ip=comm.IP,start_rad=q,
                       command_source='stationary_servo_feedback_test_only',start_source='stationary-feedback',
                       start_observed_unix_s=observed,control_status=control,feedback_initialization=evidence)
    elif a.mode=='mock':
        spec=importlib.util.spec_from_file_location('microi_mpc',next((comm.PRODUCT_BUILD/'product-install').glob('microi_mpc*.so')))
        codec=importlib.util.module_from_spec(spec);spec.loader.exec_module(codec)
        sys.path.insert(0,str(ROOT/'tools/c12b_ack_replay'));sys.path.insert(0,str(ROOT/'tests/offline'))
        from mock_window_controller import WindowController
        from agilebot_mock_rpc import MockTrajectoryRpc
        delays={};fault=None
        if a.mock_profile=='captured':
            rows=[json.loads(v) for v in (ROOT/'example/python/output/c12b_comm_test/20261124_172113_242971/packets.jsonl').read_text().splitlines()]
            delays={r['seq']:r['ack_ms']*.001 for r in rows if r.get('ack_ok')}
            delays.update({seq:.015 for seq in range(53,62)})
        elif a.mock_profile=='late_ack':delays={2:.030}
        elif a.mock_profile=='delayed80':delays={seq:.080 for seq in range(62)}
        elif a.mock_profile not in ('immediate','serial16'):fault=a.mock_profile
        server=WindowController(codec,delays=delays,fault=fault,ack_period_s=.016 if a.mock_profile=='serial16' else 0).start()
        rpc=MockTrajectoryRpc();rpc.enter_ready=lambda:server.ready.wait(.25)
        rpc.exit_ready=lambda:server.ready.is_set() and (server.stops>0 or server.closed.is_set() or server.playback_end is not None and server.playback_end<=time.monotonic())
        request.update(transport='mock',controller_ip='127.0.0.1',tcp_port=server.port,mock_use_rpc=True,rpc_port=rpc.port)
    write(output/'request.json',request)
    identity=json.loads((BUILD/'identity.json').read_text())
    identity['robot_urdf_sha256']=comm.sha(comm.MODEL)
    if (output/'hardware_profile.json').exists():identity['hardware_profile_sha256']=comm.sha(output/'hardware_profile.json')
    write(output/'build_identity.json',identity)
    print('静止保持；C++固定16ms发送、独立ACK接收；预填2包，固定63包、共1.008 s轨迹。',flush=True)
    print('ACK策略：'+({'packet20':'每包发送完成后20 ms，最多3包未确认。',
          'progress20':'首ACK40 ms、后续无推进20 ms、单包总等待52 ms，最多3包未确认。',
          'observe':'ACK迟到/缺失只记录，不以待确认数量或ACK截止阻塞发送；ERR、异常回复、断连仍退出。'}[a.ack_policy]),flush=True)
    print('不设置FIFO或缓存参数，不运行MIR/MPC或复位运动。模式：'+a.mode+'；日志：'+str(output),flush=True)
    if a.mode=='validate':
        with (output/'native.log').open('w') as log:
            run=subprocess.run([str(binary),str(output/'request.json'),str(output),'--validate-only'],cwd=ROOT,
                               env=comm.runtime_environment(),stdout=log,stderr=subprocess.STDOUT)
        code=run.returncode
    else:code=comm.run_native(binary,request,output)
    result=json.loads((output/'result.json').read_text());write(output/'native_result.json',result)
    if server:
        if not result['tcp_opened']:server.close()
        try:server.join()
        finally:rpc.close()
        mock={'rpc_requests':rpc.requests,'received_packets':len(server.received),'acknowledged_packets':len(server.acknowledged),
              'stops':server.stops,'gap_count':len(server.gaps),'maximum_queue':server.maximum_queue,
              'played_before_close':server.played_before_close,'scope':'synthetic asynchronous ACK publisher; no cabinet behaviour claim'}
        mock['passed']=bool(result['passed'] and server.stops==0 and not server.gaps and server.played_before_close and
                            rpc.requests==[rpc.TABLE,rpc.ENTER,rpc.EXIT] and not rpc.fifo_size_requests)
        write(output/'mock.json',mock);result['passed']=mock['passed']
    if web:
        post=first.hardware_postcheck(web,q);write(output/'after_readonly.json',post)
        result['native_passed']=result['passed'];result['physical_stop_verified']=post['passed']
        result['passed']=bool(result['passed'] and post['passed'] and code==0)
    write(output/'result.json',result)
    print(json.dumps(result,ensure_ascii=False,indent=2),flush=True)
    return code or (0 if (result.get('prepared') if a.mode=='validate' else result['passed']) else 1)


if __name__=='__main__':
    try:raise SystemExit(main())
    except KeyboardInterrupt:print('已取消。',file=sys.stderr);raise SystemExit(130)
    except (ValueError,KeyError,OSError,subprocess.CalledProcessError) as e:
        print('保持诊断未完成：'+str(e),file=sys.stderr);raise SystemExit(1)
