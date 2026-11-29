"""Cabinet preparation gates; every subprocess uses --validate-only."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
import c12b_dangerous_hardware as hardware
from run_c12b_damping_latency import environment

class HardwarePreparation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory=hardware.BUILD/'validate'
        cls.binary=hardware.BUILD/'native/c12b_dangerous_hardware'
        if not cls.binary.exists():raise unittest.SkipTest('requires local matching native preparation build')
        cls.request=json.loads((cls.directory/'request.json').read_text())
        cls.session=json.loads((cls.directory/'session.json').read_text())
        identity=json.loads((hardware.APPROVED_BUILD/'identity.json').read_text())
        cls.env=environment(ROOT/identity['runtime_overlay'])

    def rejected(self,mutate_request=None,mutate_session=None):
        request=copy.deepcopy(self.request);session=copy.deepcopy(self.session)
        if mutate_request:mutate_request(request)
        if mutate_session:mutate_session(session)
        with tempfile.TemporaryDirectory(dir=hardware.BUILD) as temporary:
            out=Path(temporary);(out/'request.json').write_text(json.dumps(request));(out/'session.json').write_text(json.dumps(session))
            r=subprocess.run([str(self.binary),str(out/'request.json'),str(out/'session.json'),str(out),'--validate-only'],
                cwd=ROOT,env=self.env,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=10)
            result=json.loads((out/'result.json').read_text())
            self.assertNotEqual(r.returncode,0);self.assertTrue(result['failure'])
            self.assertFalse(result['tcp_connection_attempted']);self.assertFalse(result['tcp_opened'])
    def test_cannot_change_qp_cap(self):self.rejected(lambda r:r.update(max_solver_iterations=40))
    def test_cannot_lower_geometry_samples(self):self.rejected(lambda r:r.update(segment_samples=1))
    def test_cannot_lower_clearance(self):self.rejected(lambda r:r.update(safe_distance_m=.029))
    def test_cannot_change_goal(self):self.rejected(lambda r:r['targets'][-1]['position'].__setitem__(0,0))
    def test_cannot_change_task_binding(self):self.rejected(mutate_session=lambda s:s.update(task_sha256='0'*64))
    def test_cannot_insert_unsupported_prefix(self):self.rejected(mutate_session=lambda s:s.update(target_count=26))
    def test_rejects_obsolete_hardware_fifo_mapping(self):
        self.rejected(mutate_session=lambda s:s.update(transport='agilebot',controller_fifo_packets=2))
    def test_cache_must_be_integer(self):
        self.rejected(mutate_session=lambda s:s.update(controller_cache_frames=True))
    def test_cannot_map_mock_capacity_into_cache_rpc(self):
        self.rejected(mutate_session=lambda s:s.update(controller_cache_frames=3))
    def test_rejects_regressed_cache_lower_limit(self):
        self.rejected(mutate_session=lambda s:s.update(controller_cache_frames=1))
    def test_approved_reuses_offline_settings(self):
        task,request,_=hardware.approved()
        self.assertEqual(request,self.request);self.assertEqual(request['targets'],task['targets'])
        self.assertEqual(request['safe_stop_dwell_cycles'],200)
        self.assertEqual(request['dangerous_maximum_cycles_per_target'],4000)
    def test_sender_contains_no_original_geometry_query(self):
        source=(ROOT/'tools/c12b_dangerous_hardware/main.cpp').read_text()
        self.assertNotIn('auditor.query(',source)
        self.assertNotIn('queryClearance(',source)
        self.assertIn('prepareStepWithBudget',source)
        self.assertIn('checkCubicSegment',source)
        self.assertIn('checkAnalyticState',source)
    def test_dangerous_postcheck_uses_final_command(self):
        source=Path(hardware.__file__).read_text()
        self.assertIn("first.hardware_postcheck(web,final)",source)
        self.assertIn("data.get('final_state',{}).get('q'",source)
    def test_failure_can_still_have_verified_physical_stop(self):
        data={'native_passed':False,'failure':'prediction batch deadline'}
        hardware.finalize_hardware_result(data,{'passed':True,'errors':[]},1)
        self.assertTrue(data['physical_stop_verified'])
        self.assertFalse(data['task_completed']);self.assertFalse(data['passed'])
    def test_success_requires_both_command_completion_and_stop(self):
        for native,post,code in ((True,False,0),(True,True,1),(False,True,0)):
            data={'native_passed':native,'failure':''}
            hardware.finalize_hardware_result(data,{'passed':post,'errors':[]},code)
            self.assertFalse(data['passed']);self.assertEqual(data['physical_stop_verified'],post)
        data={'native_passed':True,'failure':''}
        hardware.finalize_hardware_result(data,{'passed':True,'errors':[]},0)
        self.assertTrue(data['passed'] and data['task_completed'] and data['physical_stop_verified'])
    def test_historical_failure_stop_flags_can_be_recomputed(self):
        path=ROOT/'example/python/output/c12b_dangerous_goals/20261124_144917_480554'
        if not path.exists():self.skipTest('requires recorded cabinet failure')
        data=json.loads((path/'native_result.json').read_text());post=json.loads((path/'after_readonly.json').read_text())
        hardware.finalize_hardware_result(data,post,1)
        self.assertFalse(data['passed']);self.assertTrue(data['physical_stop_verified'])
    def test_guard_does_not_rebase_clock_on_ack(self):
        text=(ROOT/'tools/c12b_dangerous_hardware/acked_queue_guard.h').read_text()
        self.assertEqual(text.count('anchor_=before_first_write'),1)
        self.assertIn('kConsumptionRate=1.',text)
    def test_stop_precedes_failure_diagnostic_allocation(self):
        text=(ROOT/'tools/c12b_dangerous_hardware/main.cpp').read_text()
        catch=text[text.index('catch(const std::exception& e)'):]
        self.assertLess(catch.index('observed.sendStop()'),catch.index('observed.queueBudgetReport()'))

if __name__=='__main__':unittest.main()
