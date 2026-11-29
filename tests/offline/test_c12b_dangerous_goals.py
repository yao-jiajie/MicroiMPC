"""Unsafe goals are diagnostics inputs; only sustained safe motion can finish them."""
import copy
import importlib.util
import json
import math
import os
import csv
import shutil
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

REPO = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('dangerous_entry', REPO/'example/python/c12b_dangerous_goals.py')
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)


class EntryTests(unittest.TestCase):
    def test_task_keeps_the_exact_original17_and_appends_ten_distinct_unsafe_goals(self):
        task = entry.load_task()
        original = json.loads(entry.original.TASK.read_text())
        self.assertEqual(task['start'], original['start'])
        self.assertEqual(task['targets'][:17], original['targets'])
        self.assertEqual(len(task['targets']), 27)
        appended = task['targets'][17:]
        self.assertEqual(sum(t['danger_kind']=='inside_original_proxy' for t in appended), 7)
        self.assertEqual(task['depth_schedule']['requested_distances_m'],
                         [.025, .015, .005, -.002, -.005, -.010, -.020, -.030, -.040, -.050])
        for t in appended:
            self.assertEqual(t['acceptance_mode'], 'safe_stop')
            self.assertLess(t['declared_model_h_m'], -1e-5)
            self.assertLess(t['declared_original_environment_distance_m'], .030-1e-5)

    def test_depth_order_cap_and_independent_geometry_mismatch_are_rejected(self):
        original = entry.load_task()
        def order(t): t['depth_schedule']['requested_distances_m'].reverse()
        def cap(t): t['depth_schedule']['requested_distances_m'][-1] = -.051
        def declared(t): t['targets'][-1]['declared_original_environment_distance_m'] = -.0501
        for change in (order, cap, declared):
            with self.subTest(change=change.__name__):
                task = copy.deepcopy(original)
                change(task)
                with self.assertRaises(ValueError): entry.validate_depth_schedule(task)
        measured = [{'original_environment_h_m':t['declared_original_environment_distance_m']-.030,
                     'model_h_m':t['declared_model_h_m']} for t in original['targets'][17:]]
        measured[-1]['original_environment_h_m'] -= .001
        with self.assertRaises(ValueError): entry.validate_depth_schedule(original, measured)

    def test_changed_prefix_missing_goal_duplicate_and_distance_acceptance_are_rejected(self):
        original = entry.load_task()
        def prefix(t): t['targets'][0]['position'][0] += .01
        def missing(t): t['targets'].pop()
        def duplicate(t): t['targets'][-1] = copy.deepcopy(t['targets'][-2])
        def distance(t): t['targets'][-1]['acceptance_mode'] = 'safe_near_stop'
        def nonfinite(t): t['targets'][-1]['position'][0] = math.nan
        for change in (prefix, missing, duplicate, distance, nonfinite):
            with self.subTest(change=change.__name__), tempfile.TemporaryDirectory() as temp:
                task = copy.deepcopy(original)
                change(task)
                p = Path(temp)/'task.json'
                p.write_text(json.dumps(task))
                with self.assertRaises(ValueError): entry.load_task(p)

    def test_prepare_preserves_direct_goals_with_nearest_stop_disabled_and_no_distance_gate(self):
        task = entry.load_task()
        with tempfile.TemporaryDirectory() as temp, patch.object(entry.original, 'prepare', return_value=({}, {})), \
                patch.object(entry.comm, 'ReadOnlyWeb', side_effect=AssertionError('no robot reads')):
            request = entry.prepare(Path(temp), task)
        self.assertEqual(request['targets'], task['targets'])
        self.assertEqual(request['start'], task['start'])
        self.assertEqual(request['robot_transport'], 'disabled')
        self.assertEqual(request['segment_samples'], 16)
        self.assertEqual(request['safe_stop_dwell_cycles'], 20)
        self.assertEqual(request['minimum_response_cycles'], 30)
        self.assertEqual(request['near_stationary_cost_tolerance'], .001)
        self.assertEqual(request['hpipm_inset_tolerance_fraction'], .01)
        self.assertEqual(request['unsafe_goal_policy'], 'direct')
        self.assertEqual(request['nearest_stop_reserve_m'], .0005)
        self.assertEqual(request['original_geometry_policy'],'deferred')
        self.assertEqual(request['stop_update_policy'],'once')
        for key in ('controller_ip', 'tcp_port', 'near_stop_joint_error_rad', 'near_stop_tcp_error_m'):
            self.assertNotIn(key, request)

    def test_hardware_mode_is_not_an_available_cli_choice(self):
        with patch.object(entry, 'ensure_native') as build, \
                patch.object(entry.comm, 'ReadOnlyWeb') as web, self.assertRaises(SystemExit):
            entry.main(['--mode', 'send'])
        build.assert_not_called()
        web.assert_not_called()


@unittest.skipUnless(os.environ.get('C12B_DANGEROUS_CASE'), 'set C12B_DANGEROUS_CASE to a 27-target task attempt')
class FullSequenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case = Path(os.environ['C12B_DANGEROUS_CASE'])
        cls.result = json.loads((cls.case/'result.json').read_text())
        cls.request = json.loads((cls.case/'request.json').read_text())

    def test_sequence_preserves_order_and_never_skips_a_failed_goal(self):
        r = self.result
        self.assertFalse(r['robot_transport_opened'])
        self.assertGreaterEqual(len(r['segments']), 17)
        self.assertLessEqual(len(r['segments']), 27)
        self.assertEqual(self.request['targets'], entry.load_task()['targets'])
        self.assertEqual([s['index'] for s in r['segments']], list(range(len(r['segments']))))
        for s, t in zip(r['segments'], self.request['targets']):
            self.assertEqual(s['name'], t['name'])
            self.assertEqual(s['goal'], t['position'])
        for s in r['segments'][:-1]: self.assertTrue(s['accepted'])
        complete = len(r['segments']) == 27 and r['segments'][-1]['accepted']
        self.assertEqual(r['passed'], complete)
        if not complete:
            self.assertFalse(r['segments'][-1]['accepted'])
            self.assertTrue(r['failure'])

    def test_dangerous_endpoints_are_really_unsafe_in_both_declared_models(self):
        endpoints = self.result['endpoint_geometry']
        self.assertEqual(len(endpoints), 27)
        for e in endpoints[17:]:
            self.assertLess(e['model_h_m'], -1e-5)
            self.assertLess(e['original_environment_h_m'], -1e-5)
        self.assertEqual(sum(e['original_environment_h_m']<-.030 for e in endpoints[17:]), 7)
        entry.validate_depth_schedule(entry.load_task(), endpoints[17:])

    def test_transitions_retain_analytic_qva_and_never_reset_at_a_new_goal(self):
        trace = self.result['trace']
        segments = self.result['segments']
        for previous, current in zip(segments, segments[1:]):
            self.assertEqual(previous['final_state'], current['initial_state'])
            self.assertEqual(previous['end_cycle'], current['start_cycle'])
        for k, row in enumerate(trace):
            initial = self.result['segments'][0]['initial_state'] if k==0 else trace[k-1]
            for j in range(6):
                q, v, a, jerk = initial['q'][j], initial['v'][j], initial['a'][j], row['jerk'][j]
                self.assertAlmostEqual(row['q'][j], q+v*.016+a*.016**2/2+jerk*.016**3/6, delta=2e-12)
                self.assertAlmostEqual(row['v'][j], v+a*.016+jerk*.016**2/2, delta=2e-12)
                # StateEstimator stores derivatives in position history; two
                # subtractions amplify floating-point position rounding by T^-2.
                acceleration_roundoff = max(2e-12, 2*math.ulp(max(1., abs(q)))/.016**2)
                self.assertAlmostEqual(row['a'][j], a+jerk*.016, delta=acceleration_roundoff)

    def test_each_dangerous_goal_has_a_complete_dense_safe_stationary_window(self):
        r = self.result
        self.assertTrue(r['configuration']['goal_error_is_diagnostic_only'])
        self.assertTrue(r['configuration']['tcp_distance_is_diagnostic_only'])
        for s in r['segments'][17:]:
            self.assertEqual(s['acceptance_mode'], 'safe_stop')
            if not s['accepted']:
                self.assertLess(s['settled_cycles'], 20)
                continue
            self.assertGreaterEqual(s['end_cycle']-s['start_cycle'], 30)
            self.assertGreaterEqual(s['settled_cycles'], 20)
            for t in r['trace'][s['end_cycle']-20:s['end_cycle']]:
                self.assertEqual(t['target_index'], s['index'])
                self.assertLessEqual(t['executed_maximum_velocity_rad_s'], .0002)
                self.assertLessEqual(t['executed_maximum_acceleration_rad_s2'], .001)
                self.assertTrue(math.isfinite(t['executed_maximum_jerk_rad_s3']))
                self.assertTrue(t['physical_limits_verified'])
                self.assertLessEqual(t['position_drift_rad'], .0001)
                self.assertGreaterEqual(t['executed_minimum_model_h_m'], -1e-5)
            # The requested endpoint is never claimed reached merely because
            # the safe stop has been accepted.
            self.assertGreater(s['goal_error_rad'], .0001)

    def test_every_executed_ms_is_audited_and_original_goals_still_require_arrival(self):
        r = self.result
        self.assertEqual(r['dense_audit']['samples'], r['cycles']*16)
        self.assertTrue(r['dense_audit']['before_commit'])
        for key in ('minimum_model_h_m', 'minimum_original_environment_h_m', 'minimum_original_self_h_m'):
            if r['dense_audit'][key] is not None:
                self.assertGreaterEqual(r['dense_audit'][key], -1e-5)
        for s in r['segments'][:17]:
            self.assertEqual(s['acceptance_mode'], 'reach')
            self.assertLessEqual(s['goal_error_rad'], .0001)
            self.assertGreaterEqual(s['settled_cycles'], 5)

    def test_original_geometry_is_deferred_and_complete_online_timing_is_reported(self):
        r=self.result
        self.assertEqual(r['configuration']['original_geometry_policy'],'deferred')
        self.assertEqual(r['original_geometry_queries_during_online'],0)
        self.assertTrue(r['online_passed'])
        self.assertFalse(r['dense_audit']['original_before_commit'])
        audit=r['original_geometry_audit']
        self.assertTrue(audit['passed'] and audit['complete'] and audit['after_online'])
        self.assertEqual(audit['command_samples'],r['cycles']*16)
        self.assertEqual(audit['parking_samples'],sum(s['nearest_safe_stop']['parking_samples'] for s in r['segments'][17:]))
        self.assertEqual(len(r['cycle_attempts']),r['cycles'])
        for attempt,trace in zip(r['cycle_attempts'],r['trace']):
            self.assertTrue(attempt['committed'])
            self.assertEqual(attempt['full_online_ms'],trace['full_online_ms'])
            self.assertGreaterEqual(attempt['full_online_ms'],attempt['selection_ms']+attempt['reference_mpc_ms'])
        self.assertGreater(r['evidence_io_ms'],0)
        for name,count in [('original_command_audit.csv',audit['command_samples']),('original_parking_audit.csv',audit['parking_samples'])]:
            with (self.case/name).open() as stream:rows=list(csv.DictReader(stream))
            self.assertEqual(len(rows),count)
            for row in rows:
                for key in ('environment_h_m','self_h_m'):
                    if row[key]!='':self.assertGreaterEqual(float(row[key]),-1e-5)

    def test_native_refuses_hardware_transport_before_loading_any_model(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)
            request = dict(self.request, controller_ip='10.27.1.2', tcp_port=5604)
            (output/'request.json').write_text(json.dumps(request))
            p = subprocess.run([str(entry.BUILD/'c12b_dangerous_goals'), str(output/'request.json'), str(output)],
                env=entry.comm.runtime_environment(), capture_output=True, text=True, timeout=5)
            r = json.loads((output/'result.json').read_text())
            self.assertNotEqual(p.returncode, 0)
            self.assertFalse(r['passed'] or r['robot_transport_opened'])
            self.assertIn('offline-only', r['failure'])

    def test_safe_goals_bypass_governor_and_match_original_command_trace_exactly(self):
        self.assertEqual(self.result['configuration']['unsafe_goal_policy'],'nearest_safe_point')
        baseline = json.loads((REPO/'build-deps/c12b-dangerous-goals/full_27_depths50/result.json').read_text())
        length = self.result['segments'][16]['end_cycle']
        self.assertEqual(length,baseline['segments'][16]['end_cycle'])
        for segment in self.result['segments'][:17]:
            self.assertFalse(segment['nearest_safe_stop']['enabled'])
            self.assertEqual(segment['execution_goal_rad'],segment['goal'])
        for current,original in zip(self.result['trace'][:length],baseline['trace'][:length]):
            for key in ('q','v','a','jerk'):self.assertEqual(current[key],original[key])

    def test_all_dangerous_goals_select_frozen_stops_and_keep_actual_derivative_seeds(self):
        self.assertTrue(self.result['passed'])
        self.assertEqual(len(self.result['segments']),27)
        moving_seeds = 0
        for segment in self.result['segments'][17:]:
            selected = segment['nearest_safe_stop']
            self.assertTrue(selected['enabled'])
            self.assertTrue(selected['frozen_for_target'])
            self.assertEqual(selected['position_rad'],segment['execution_goal_rad'])
            self.assertNotEqual(segment['execution_goal_rad'],segment['goal'])
            self.assertEqual(selected['initial_state'],segment['initial_state'])
            with (self.case/selected['raw_profile_csv']).open() as f:raw=list(csv.DictReader(f))
            with (self.case/selected['parking_profile_csv']).open() as f:parking=list(csv.DictReader(f))
            chosen,blocked=selected['selected_raw_index'],selected['first_blocked_raw_index']
            self.assertLess(chosen,blocked)
            self.assertEqual(selected['candidates_tested'],blocked-chosen)
            for row in raw[:blocked]:self.assertGreaterEqual(float(row['checked_clearance_h_m']),-1e-5)
            self.assertGreaterEqual(float(raw[chosen]['checked_clearance_h_m']),.0005)
            self.assertLess(float(raw[blocked]['checked_clearance_h_m']),-1e-5)
            for row in parking:self.assertGreaterEqual(float(row['checked_clearance_h_m']),-1e-5)
            self.assertGreaterEqual(float(parking[-1]['checked_clearance_h_m']),.0005)
            for axis in range(6):
                self.assertEqual(float(raw[chosen][f'q{axis+1}']),segment['execution_goal_rad'][axis])
                for key in ('q','v','a'):
                    for profile in (raw,parking):
                        self.assertAlmostEqual(float(profile[0][f'{key}{axis+1}']),
                            segment['initial_state'][key][axis],delta=1e-9)
                self.assertAlmostEqual(float(parking[-1][f'q{axis+1}']),segment['execution_goal_rad'][axis],delta=1e-9)
                self.assertAlmostEqual(float(parking[-1][f'v{axis+1}']),0.,delta=1e-9)
                self.assertAlmostEqual(float(parking[-1][f'a{axis+1}']),0.,delta=1e-9)
            moving_seeds += any(abs(x)>1e-8 for k in ('v','a') for x in segment['initial_state'][k])
        self.assertGreater(moving_seeds,0,'full sequence must exercise nonzero command derivatives')
        self.assertTrue(all(row['execution_goal_unchanged'] for row in self.result['trace']))

    def test_parking_evidence_rejects_a_safe_endpoint_with_invalid_interior(self):
        sys_path = str(REPO/'tools')
        import sys
        sys.path.insert(0,sys_path)
        from audit_c12b_dangerous_goals import audit_nearest_stop
        profile=json.loads((REPO/'assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json').read_text())['limits']
        limits={'q_min':profile['position_min'],'q_max':profile['position_max'],
                'v_max':[.5*x for x in profile['velocity_max']],
                'a_max':profile['acceleration_max'],'jerk_max':profile['jerk_max']}
        segment=self.result['segments'][17]
        with tempfile.TemporaryDirectory() as temp:
            directory=Path(temp)
            for key in ('raw_profile_csv','parking_profile_csv'):
                name=segment['nearest_safe_stop'][key]
                shutil.copyfile(self.case/name,directory/name)
            path=directory/segment['nearest_safe_stop']['parking_profile_csv']
            with path.open() as f:
                reader=csv.DictReader(f);columns=reader.fieldnames;rows=list(reader)
            rows[len(rows)//2]['checked_clearance_h_m']='-0.001'
            with path.open('w') as f:
                writer=csv.DictWriter(f,fieldnames=columns);writer.writeheader();writer.writerows(rows)
            with self.assertRaises(AssertionError):audit_nearest_stop(directory,segment,limits)


@unittest.skipUnless(os.environ.get('C12B_DANGEROUS_TRIALS'), 'set C12B_DANGEROUS_TRIALS to ten isolated trials')
class IndependentDepthTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path = Path(os.environ['C12B_DANGEROUS_TRIALS'])
        cls.summary = json.loads((cls.path/'summary.json').read_text())
        cls.task = entry.load_task()

    def test_every_depth_is_measured_and_attempted_without_hardware(self):
        s = self.summary
        self.assertTrue(s['all_depths_tested'])
        self.assertFalse(s['robot_transport_opened'])
        self.assertEqual(len(s['trials']), 10)
        self.assertEqual(s['identity']['task_sha256'], entry.comm.sha(entry.TASK))
        self.assertEqual(s['runner_sha256'],entry.comm.sha(REPO/'tools/run_c12b_dangerous_depth_trials.py'))
        self.assertEqual(s['identity']['entry_sha256'],entry.comm.sha(REPO/'example/python/c12b_dangerous_goals.py'))
        self.assertEqual(s['identity']['helper']['binary_sha256'],entry.comm.sha(entry.BUILD/'c12b_dangerous_goals'))
        endpoints = []
        for trial, target in zip(s['trials'], self.task['targets'][17:]):
            case = REPO/trial['case']
            r = json.loads((case/'result.json').read_text())
            request = json.loads((case/'request.json').read_text())
            self.assertEqual(entry.comm.sha(case/'result.json'),trial['result_sha256'])
            self.assertEqual(entry.comm.sha(case/'request.json'),trial['request_sha256'])
            self.assertEqual(request['targets'], [target])
            self.assertEqual(request['start'], self.task['targets'][16]['position'])
            self.assertEqual(request['robot_transport'],'disabled')
            self.assertEqual(request['horizon'],32)
            self.assertEqual(request['segment_samples'],16)
            self.assertEqual(request['maximum_cycles_per_target'],1000)
            self.assertEqual(json.loads((case/'build_identity.json').read_text()),s['identity'])
            self.assertTrue(request['diagnostic_only'])
            self.assertFalse(r['robot_transport_opened'])
            endpoints.append(r['endpoint_geometry'][0])
        entry.validate_depth_schedule(self.task,endpoints)

    def test_failed_stops_stay_failed_and_every_committed_path_keeps_hard_limits(self):
        for trial in self.summary['trials']:
            r = json.loads((REPO/trial['case']/'result.json').read_text())
            self.assertEqual(trial['passed'], r['passed'])
            self.assertTrue(trial['continuous_time_physical_limits']['passed'])
            self.assertEqual(r['dense_audit']['samples'],r['cycles']*16)
            for key in ('minimum_model_h_m','minimum_original_environment_h_m','minimum_original_self_h_m'):
                h = r['dense_audit'][key]
                if h is not None: self.assertGreaterEqual(h,-1e-5)
            segment = r['segments'][0]
            self.assertEqual(segment['accepted'],r['passed'])
            if r['passed']:
                for row in r['trace'][-20:]:
                    self.assertLessEqual(row['executed_maximum_velocity_rad_s'],.0002)
                    self.assertLessEqual(row['executed_maximum_acceleration_rad_s2'],.001)
                    self.assertLessEqual(row['position_drift_rad'],.0001)
            else:
                self.assertTrue(r['failure'])
                self.assertLess(segment['settled_cycles'],20)
        self.assertEqual(self.summary['accepted_count'],sum(t['passed'] for t in self.summary['trials']))


if __name__ == '__main__':
    unittest.main()
