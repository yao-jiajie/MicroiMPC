"""Real C++ provider/solver/codec/client against a loopback cabinet FIFO.

Run explicitly with the matching built module, after building the native entry.
No physical controller address is used. Hardware-metadata rejection cases use
an unused loopback port and must reject before attempting TCP.
"""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO/'tools'))
from mock_agilebot_controller import MockAgilebotController
from optimized_realtime_build import BUILD, sha

BINARY = BUILD/'native/run_optimized_realtime'
REQUEST = BUILD/'smoke/request.json'
AVAILABLE = (os.environ.get('MICROI_MPC_TEST_LOOPBACK') == '1' and BINARY.is_file() and REQUEST.is_file()
             and importlib.util.find_spec('microi_mpc') is not None)


@unittest.skipUnless(AVAILABLE, 'opt in with MICROI_MPC_TEST_LOOPBACK=1 and prepare the matching build/request')
class OptimizedRealtimeWire(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import microi_mpc
        cls.codec = microi_mpc
        cls.request = json.loads(REQUEST.read_text())
        cls.start = cls.request['start']
        manifest_path = Path(cls.request['manifest']); manifest = json.loads(manifest_path.read_text())
        model_path = REPO/manifest['sphere_model']; model = json.loads(model_path.read_text())
        cls.identity = {'field_binding_sha256': sha(manifest_path), 'sphere_model_sha256': sha(model_path),
                        'robot_urdf_sha256': sha(REPO/model['arm_urdf']), 'scene_sha256': sha(REPO/manifest['scene'])}

    def session(self, folder):
        first = self.start.copy(); first[0] += .0005
        second = self.start.copy(); second[0] += .001
        return {'schema': 'microimpc.virtual-realtime-session.v1', 'environment_mode': 'virtual',
                'virtual_scene_frame': 'robot_base', 'transport': 'mock', 'controller_ip': '127.0.0.1',
                'initial_command_rad': self.start, 'initial_velocity_rad_s': [0]*6,
                'initial_acceleration_rad_s2': [0]*6, 'targets': [{'position': first}, {'position': second}],
                'speed_scale': .1, 'maximum_target_step_rad': .05, 'max_duration_s': 10,
                'udp_port': 0, 'output_json': str(folder/'result.json')}

    def run_case(self, fault=None, *, retain_segments=True, query_workers=None, primal_checkpoint=0,
                 geometry_projection=0, low_latency=False):
        server = MockAgilebotController(self.codec, fault=fault,retain_segments=retain_segments).start()
        with tempfile.TemporaryDirectory(dir=BUILD) as temporary:
            folder = Path(temporary)
            session = self.session(folder); session['tcp_port'] = server.port
            session['audit_original_geometry'] = fault is None
            file = folder/'session.json'; file.write_text(json.dumps(session))
            request_file = REQUEST
            if query_workers is not None or primal_checkpoint or geometry_projection or low_latency:
                request = dict(self.request)
                if low_latency:
                    request.update(self.low_latency_request())
                if query_workers is not None:
                    request['query_workers'] = query_workers
                    request.pop('query_affinity_cpus',None)
                if primal_checkpoint:
                    request['hpipm_primal_check_after'] = primal_checkpoint
                if geometry_projection:
                    request['correction_projection_iterations'] = geometry_projection
                request_file = folder/'request.json'; request_file.write_text(json.dumps(request))
            command = ['bash', str(REPO/'build-deps/run_microimpc.sh'), 'env',
                       'LD_LIBRARY_PATH='+os.environ['LD_LIBRARY_PATH'], str(BINARY), str(request_file), str(file)]
            completed = subprocess.run(command, cwd=REPO, capture_output=True, text=True, timeout=120)
            result = json.loads((folder/'result.json').read_text())
            captures = BUILD/'wire_cases'; captures.mkdir(exist_ok=True)
            name=fault or (f'checkpoint{primal_checkpoint}' if primal_checkpoint else
                           ('normal' if retain_segments else 'bounded_capture_normal'))
            if geometry_projection:
                name += f'_projection{geometry_projection}'
            if low_latency:
                name = 'low_latency_'+name
            (captures/name).with_suffix('.json').write_text(json.dumps({
                'result': result, 'returncode': completed.returncode,
                'stdout': completed.stdout, 'stderr': completed.stderr}, indent=2))
        if not result['tcp_opened']:
            server.close()
            self.fail('entry rejected before TCP: '+result['failure']+completed.stderr)
        server.join()
        capture = json.loads((captures/name).with_suffix('.json').read_text())
        capture['mock'] = {'stops': server.stops, 'acknowledged': server.acknowledged,
            'segments': len(server.segments), 'queue_underflows': server.queue_underflows,
            'max_queue': server.max_queue, 'played_before_disconnect': server.played_before_disconnect}
        capture['mock']['segments_received']=server.received_segments
        (captures/name).with_suffix('.json').write_text(json.dumps(capture, indent=2))
        return completed, result, server

    def low_latency_request(self):
        profile=json.loads((REPO/'config/virtual_realtime_low_latency_native.json').read_text())
        available=sorted(os.sched_getaffinity(0))
        self.assertGreaterEqual(len(available),4)
        if not set(profile['query_affinity_cpus'])<=set(available):
            profile['query_affinity_cpus']=available[:4]
        profile['query_hedge_us']=0
        return profile

    def assert_resources_released(self,result):
        self.assertTrue(result['query_realtime']['enabled'])
        self.assertTrue(result['query_realtime']['effective_before_restore'])
        self.assertEqual(result['query_realtime']['restore_errors'],0)
        self.assertTrue(result['cpu_residency']['enabled'])
        self.assertTrue(result['cpu_residency']['threads_joined'])
        self.assertFalse(result['cpu_residency']['expired'])
        self.assertEqual(len(result['cpu_residency']['workers']),4)

    def test_low_latency_mock_releases_owned_resources_and_audits_wire(self):
        completed,result,server=self.run_case(low_latency=True)
        self.assertEqual(completed.returncode,0,result['failure'])
        self.assertTrue(result['all_reached'])
        self.assertEqual(result['runtime_profile'],'low_latency')
        self.assertTrue(result['original_geometry_audit']['passed'])
        self.assertEqual(server.stops,0)
        self.assertEqual(server.queue_underflows,0)
        self.assert_resources_released(result)

    def test_low_latency_ack_loss_stops_and_releases_resources(self):
        completed,result,server=self.run_case('drop_ack',low_latency=True)
        self.assertNotEqual(completed.returncode,0)
        self.assertIn('ACK',result['failure'])
        self.assertGreaterEqual(server.stops,1)
        self.assert_resources_released(result)

    def test_bounded_mock_capture_keeps_every_packet_and_full_native_audit(self):
        completed,result,server=self.run_case(retain_segments=False,query_workers=4)
        self.assertEqual(completed.returncode,0,result['failure'])
        self.assertTrue(result['all_reached'])
        self.assertEqual(result['reached_target_indices'],[0,1])
        self.assertTrue(result['original_geometry_audit']['passed'])
        self.assertEqual(result['effective_request']['query_workers'],4)
        self.assertEqual(server.segments,[])
        self.assertGreater(server.received_segments,2)
        self.assertEqual(len(result['wire']),16*server.received_segments)
        self.assertEqual(len(server.acknowledged),server.received_segments-1)
        self.assertEqual(server.stops,0)
        self.assertEqual(server.queue_underflows,0)
        self.assertTrue(server.played_before_disconnect)

    def test_checkpoint_with_geometry_correction_keeps_wire_continuity_and_original_audit(self):
        completed,result,server=self.run_case(query_workers=4, primal_checkpoint=4, geometry_projection=16)
        self.assertEqual(completed.returncode,0,result['failure'])
        self.assertTrue(result['all_reached'])
        self.assertEqual(result['reached_target_indices'],[0,1])
        self.assertEqual(result['effective_request']['hpipm_primal_check_after'],4)
        self.assertEqual(result['effective_request']['correction_projection_iterations'],16)
        self.assertEqual(result['effective_request']['query_workers'],4)
        self.assertTrue(result['original_geometry_audit']['passed'])
        self.assertEqual(server.stops,0)
        self.assertEqual(server.queue_underflows,0)
        self.assertEqual(len(result['wire']),16*server.received_segments)

    def test_two_goals_share_one_stream_and_analytic_cubics(self):
        completed, result, server = self.run_case()
        self.assertEqual(completed.returncode, 0, result['failure']+completed.stderr)
        self.assertTrue(result['all_reached'])
        self.assertFalse(result['robot_transport_opened'])
        self.assertTrue(result['tcp_opened'])
        self.assertEqual(server.stops, 0)
        self.assertEqual(server.queue_underflows, 0)
        self.assertLessEqual(server.max_queue, 2)
        self.assertTrue(server.played_before_disconnect)
        self.assertEqual(result['reached_target_indices'], [0, 1])
        self.assertTrue(result['original_geometry_audit']['passed'])
        wire = result['wire']
        self.assertEqual(len(wire), len(server.segments)*16)
        for i, point in enumerate(wire):
            self.assertAlmostEqual(point['time_s'], i*.001, places=11)
            if i < 32:
                self.assertEqual(point['q'], self.start)
        previous_q, previous_v, previous_a = self.start, [0]*6, [0]*6
        for offset in range(32, len(wire), 16):
            segment = wire[offset:offset+16]
            jerk = [(segment[-1]['a'][j]-previous_a[j])/.016 for j in range(6)]
            for sample, point in enumerate(segment, 1):
                for j in range(6):
                    t = sample*.001
                    expected_q = previous_q[j]+previous_v[j]*t+.5*previous_a[j]*t*t+jerk[j]*t*t*t/6
                    expected_v = previous_v[j]+previous_a[j]*t+.5*jerk[j]*t*t
                    self.assertAlmostEqual(point['q'][j], expected_q, places=10)
                    self.assertAlmostEqual(point['v'][j], expected_v, places=10)
            previous_q, previous_v, previous_a = segment[-1]['q'], segment[-1]['v'], segment[-1]['a']
        for d in result['trace']:
            self.assertLessEqual(d['work_ms'], 16)
            self.assertGreaterEqual(d['cycle_ms'], d['ack_ms'])
            self.assertAlmostEqual(d['cycle_ms']-d['ack_ms'], d['work_ms'], places=7)
        self.assertTrue(server.segments[-1]['last_fragment'])
        self.assertEqual(len(server.acknowledged), len(server.segments)-1)

    def test_ack_loss_stops_without_committing_the_unacknowledged_segment(self):
        completed, result, server = self.run_case('drop_ack')
        self.assertNotEqual(completed.returncode, 0)
        self.assertIn('ACK', result['failure'])
        self.assertGreaterEqual(server.stops, 1)
        last_acked = server.segments[server.acknowledged[-1]]['points'][-1]
        for j in range(6):
            self.assertAlmostEqual(result['final_state']['q'][j], last_acked['position'][j], places=11)
        self.assertEqual(len(server.segments), 4)

    def test_wrong_ack_stops_without_retransmission(self):
        completed, result, server = self.run_case('wrong_ack')
        self.assertNotEqual(completed.returncode, 0)
        self.assertIn('expected ACK', result['failure'])
        self.assertGreaterEqual(server.stops, 1)
        self.assertEqual(len(server.segments), 4)

    def test_disconnect_does_not_commit_an_unacknowledged_segment(self):
        completed, result, server = self.run_case('disconnect')
        self.assertNotEqual(completed.returncode, 0)
        self.assertIn('ACK', result['failure'])
        self.assertEqual(len(server.segments), 4)
        previous = server.segments[server.acknowledged[-1]]['points'][-1]
        for j in range(6):
            self.assertAlmostEqual(result['final_state']['q'][j], previous['position'][j], places=11)

    def test_invalid_start_rejects_without_opening_tcp(self):
        with tempfile.TemporaryDirectory(dir=BUILD) as temporary:
            folder = Path(temporary); session = self.session(folder)
            session['initial_velocity_rad_s'][0] = .1
            file = folder/'session.json'; file.write_text(json.dumps(session))
            completed = subprocess.run(['bash', str(REPO/'build-deps/run_microimpc.sh'), 'env',
                'LD_LIBRARY_PATH='+os.environ['LD_LIBRARY_PATH'], str(BINARY), str(REQUEST), str(file)],
                cwd=REPO, capture_output=True, text=True, timeout=30)
            result = json.loads((folder/'result.json').read_text())
        self.assertNotEqual(completed.returncode, 0)
        self.assertFalse(result['tcp_connection_attempted'])
        self.assertIn('at rest', result['failure'])

    def reject_session(self, *, wrong_identity=False, wrong_profile=False, wrong_parallelism=False,
                       wrong_hedging=False, candidate_override=None, low_latency=False, validate_only=False,
                       wrong_cabinet=False, stale_hardware=False, excessive_limits=False):
        with tempfile.TemporaryDirectory(dir=BUILD) as temporary:
            folder = Path(temporary); session = self.session(folder)
            session.update(transport='agilebot', tcp_port=9, model_identity=dict(self.identity),
                initial_command_source='controller_accepted_command_at_rest', initial_command_unix_s=0,
                robot_model_confirmed=True, identity_joint_mapping_confirmed=True, bare_flange_confirmed=True,
                virtual_base_frame_confirmed=True, trajectory_mode_ready=True)
            if wrong_identity:
                session['model_identity']['robot_urdf_sha256'] = '0'*64
            request = dict(self.request)
            if low_latency:
                request.update(self.low_latency_request())
            request['query_hedge_us'] = 250 if wrong_hedging else 0
            if wrong_profile:
                request['max_solver_iterations'] = 4
            if wrong_parallelism:
                request['query_workers'] = 4
            if candidate_override is not None:
                request.update(candidate_override)
            request_file = folder/'request.json'; request_file.write_text(json.dumps(request))
            # Synthetic read-only profile for loopback-only negative tests. No
            # real cabinet is queried, and no real-controller address is used.
            xml = ET.parse(request['arm_urdf']).getroot()
            joints = [j for j in xml.findall('joint') if j.attrib.get('type') == 'revolute']
            limits = {'dof':6}
            for field,attr in (('position_min','lower'),('position_max','upper'),('velocity_max','velocity'),
                               ('acceleration_max','acceleration'),('jerk_max','jerk')):
                limits[field] = [float(j.find('limit').attrib[attr]) for j in joints]
            if excessive_limits:
                limits['velocity_max'][0] *= .5
            profile={'schema':'microimpc.agilebot-hardware.v1','read_only':True,
                'observed_unix_s':0 if stale_hardware else time.time(),'controller_ip':'127.0.0.1',
                'robot':{'robotModel':'GBT-C12B' if wrong_cabinet else 'GBT-C12A'},
                'limits':limits,'control_status':0,'general_version':'synthetic test profile'}
            profile_path=folder/'hardware_profile.json'; profile_path.write_text(json.dumps(profile))
            session.update(hardware_profile_path=str(profile_path),hardware_profile_sha256=sha(profile_path))
            file = folder/'session.json'; file.write_text(json.dumps(session))
            command=['bash', str(REPO/'build-deps/run_microimpc.sh'), 'env',
                'LD_LIBRARY_PATH='+os.environ['LD_LIBRARY_PATH'], str(BINARY), str(request_file), str(file)]
            if validate_only:
                command.append('--validate-only')
            completed = subprocess.run(command,cwd=REPO, capture_output=True, text=True, timeout=120)
            result = json.loads((folder/'result.json').read_text())
        if validate_only:
            self.assertEqual(completed.returncode,0,result['failure'])
        else:
            self.assertNotEqual(completed.returncode, 0)
        self.assertFalse(result['tcp_connection_attempted'])
        self.assertFalse(result['robot_transport_opened'])
        return result

    def test_low_latency_hardware_preflight_keeps_network_and_scheduling_off(self):
        result=self.reject_session(low_latency=True,validate_only=True)
        self.assertTrue(result['prepared'])
        self.assertTrue(result['validation_only'])
        self.assertEqual(result['runtime_profile'],'low_latency')
        self.assertFalse(result['query_realtime']['enabled'])
        self.assertFalse(result['cpu_residency']['enabled'])

    def test_c12b_cabinet_cannot_use_c12a_urdf_or_sphere_binding(self):
        result=self.reject_session(wrong_cabinet=True)
        self.assertIn('cabinet model does not match loaded URDF',result['failure'])

    def test_old_hardware_profile_rejects_before_tcp(self):
        result=self.reject_session(stale_hardware=True)
        self.assertIn('hardware profile is stale',result['failure'])

    def test_model_limit_above_cabinet_bound_rejects_before_tcp(self):
        result=self.reject_session(excessive_limits=True)
        self.assertIn('bounds exceed',result['failure'])

    def test_low_latency_stale_hardware_command_rejects_and_releases_resources(self):
        result=self.reject_session(low_latency=True)
        self.assertIn('snapshot is stale',result['failure'])
        self.assert_resources_released(result)

    def test_low_latency_operator_model_mismatch_still_rejects(self):
        result=self.reject_session(low_latency=True,wrong_identity=True)
        self.assertIn('model identity',result['failure'])

    def test_partial_low_latency_profile_rejects_before_connect(self):
        result=self.reject_session(low_latency=True,candidate_override={'hpipm_primal_check_after':3})
        self.assertIn('complete validated',result['failure'])

    def test_stale_accepted_command_rejects_before_connect(self):
        self.assertIn('snapshot is stale', self.reject_session()['failure'])

    def test_operator_model_mismatch_rejects_before_connect(self):
        self.assertIn('model identity', self.reject_session(wrong_identity=True)['failure'])

    def test_different_solver_profile_rejects_before_connect(self):
        self.assertIn('working_set8', self.reject_session(wrong_profile=True)['failure'])

    def test_unprofiled_parallelism_rejects_for_hardware(self):
        self.assertIn('working_set8', self.reject_session(wrong_parallelism=True)['failure'])

    def test_owned_query_hedging_stays_virtual(self):
        self.assertIn('working_set8', self.reject_session(wrong_hedging=True)['failure'])

    def test_candidate_gradient_experiments_stay_virtual(self):
        for override in ({'clearance_validation': False}, {'candidate_rows_below_m': .001}):
            with self.subTest(override=override):
                self.assertIn('candidate rows require a virtual session',
                              self.reject_session(candidate_override=override)['failure'])

    def test_geometry_backoff_experiment_stays_virtual(self):
        self.assertIn('geometry backoff requires a virtual session',
                      self.reject_session(candidate_override={'hpipm_geometry_backoff_m':.00005})['failure'])

    def test_unprofiled_checkpoint_rejects_for_hardware(self):
        self.assertIn('primal checkpoint requires a virtual session',
                      self.reject_session(candidate_override={'hpipm_primal_check_after':4})['failure'])


if __name__ == '__main__':
    unittest.main()
