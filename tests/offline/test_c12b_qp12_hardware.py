"""QP12 cabinet configuration rejection tests; no controller connections."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
import c12b_qp12_hardware as hardware


class Qp12Preparation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.binary=hardware.BUILD/'native/c12b_dangerous_hardware'
        directory=hardware.BUILD/'validate'
        if not cls.binary.exists() or not (directory/'session.json').exists():
            raise unittest.SkipTest('requires matching QP12 native validation build')
        cls.request=json.loads((directory/'request.json').read_text())
        cls.session=json.loads((directory/'session.json').read_text())
        cls.env=hardware.legacy.environment(hardware.OVERLAY)

    def rejected(self,session_change=None,request_change=None):
        request=copy.deepcopy(self.request);session=copy.deepcopy(self.session)
        if session_change:session_change(session)
        if request_change:request_change(request)
        with tempfile.TemporaryDirectory(dir=hardware.BUILD) as temporary:
            out=Path(temporary)
            (out/'request.json').write_text(json.dumps(request))
            (out/'session.json').write_text(json.dumps(session))
            run=subprocess.run([str(self.binary),str(out/'request.json'),str(out/'session.json'),str(out),
                                '--validate-only'],cwd=ROOT,env=self.env,capture_output=True,timeout=15)
            result=json.loads((out/'result.json').read_text())
            self.assertNotEqual(run.returncode,0)
            self.assertTrue(result['failure'])
            self.assertFalse(result['tcp_connection_attempted'])
            self.assertFalse(result['tcp_opened'])

    def test_old_qp_cap_rejected(self):self.rejected(lambda s:s.update(qp_iteration_cap=20))
    def test_unbounded_budget_rejected(self):self.rejected(lambda s:s.update(algorithm_only=True))
    def test_full_archive_rejected(self):self.rejected(lambda s:s.update(store_forecasts=True))
    def test_fixed_damping_rejected(self):self.rejected(lambda s:s.update(damping_policy='fixed'))
    def test_unverified_weight_rejected(self):
        self.rejected(lambda s:s['tail_damping_cost'].update(weight=.001))
    def test_hot_start_trial_rejected(self):self.rejected(lambda s:s.update(latency_initialization='scp_hot'))
    def test_eager_rows_trial_rejected(self):self.rejected(lambda s:s.update(forecast_eager_rows=True))
    def test_danger_checkpoint_rejected(self):self.rejected(lambda s:s.update(dangerous_primal_checkpoint=8))
    def test_tail_start_rejected(self):self.rejected(lambda s:s.update(initial_target_index=17))
    def test_wrong_initial_pose_rejected(self):
        self.rejected(lambda s:s['initial_state']['q'].__setitem__(0,0.))
    def test_nonzero_initial_velocity_rejected(self):
        self.rejected(lambda s:s['initial_state']['v'].__setitem__(0,.001))
    def test_wrong_forecast_proof_rejected(self):self.rejected(lambda s:s.update(forecast_report_sha256='0'*64))
    def test_old_cache_parameter_rejected(self):self.rejected(lambda s:s.update(controller_cache_frames=1))
    def test_lower_clearance_rejected(self):self.rejected(request_change=lambda r:r.update(safe_distance_m=.029))
    def test_fewer_geometry_samples_rejected(self):self.rejected(request_change=lambda r:r.update(segment_samples=1))
    def test_prepared_effective_configuration(self):
        r=json.loads((hardware.BUILD/'validate/result.json').read_text())
        self.assertTrue(r['prepared'])
        self.assertFalse(r['tcp_connection_attempted'])
        self.assertEqual(r['qp_iteration_trial']['effective_safe_cap'],12)
        self.assertEqual(r['qp_iteration_trial']['effective_danger_cap'],12)
        self.assertEqual(r['tail_damping_cost']['weight'],.0002)
        self.assertEqual(r['execution_profile'],'qp12_forecast_terminal_v1')


if __name__=='__main__':unittest.main()
