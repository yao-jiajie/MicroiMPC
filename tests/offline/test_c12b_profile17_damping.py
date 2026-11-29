"""Verify saved 17-target options, actual RR1, motion and stopping evidence."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_profile17_damping import audit,audit_case


@unittest.skipUnless(os.environ.get('C12B_PROFILE17_DAMPING_CASES'),'set C12B_PROFILE17_DAMPING_CASES to completed runs')
class Profile17DampingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.base=Path(os.environ['C12B_PROFILE17_DAMPING_CASES'])

    def changed(self,edit,source='r1_damping_danger_25',geometry=False):
        original=self.base/source
        with tempfile.TemporaryDirectory() as tmp:
            case=Path(tmp)
            for path in original.iterdir():
                if path.is_file() and path.name not in ('result.json','original_command_audit.csv'):
                    (case/path.name).symlink_to(path.resolve())
            result=json.loads((original/'result.json').read_text());edit(result)
            (case/'result.json').write_text(json.dumps(result))
            text=(original/'original_command_audit.csv').read_text()
            if geometry:
                lines=text.splitlines();r=lines[2].split(',');r[2]='-0.001';lines[2]=','.join(r);text='\n'.join(lines)+'\n'
            (case/'original_command_audit.csv').write_text(text)
            with self.assertRaises(AssertionError):audit_case(case)

    def test_actual_configuration_scheduler_and_all_motion_evidence(self):
        report=audit(self.base)
        self.assertTrue(report['audit_passed'])
        self.assertGreaterEqual(len(report['cases']),4)
        self.assertTrue(all(c['query_realtime_verified'] for c in report['cases']))

    def test_claimed_dense_prediction_profile_is_rejected(self):
        self.changed(lambda r:r['effective_profile17'].update(segment_samples=16))

    def test_fake_realtime_scheduler_is_rejected(self):
        self.changed(lambda r:r['query_realtime'].update(effective_before_restore=False))

    def test_unjoined_residency_threads_are_rejected(self):
        self.changed(lambda r:r['cpu_residency'].update(threads_joined=False))

    def test_failed_merit_step_cannot_be_reported_as_a_stop(self):
        def change(r):
            r.update(passed=True,online_passed=True)
            r['segments'][0].update(accepted=True,settled_cycles=20)
        self.changed(change,source='r1_damping_danger_27')

    def test_omitted_feedback_damping_objective_is_rejected(self):
        self.changed(lambda r:r['trace'][0]['cost_audit'].update(damping_feedback=0))

    def test_original_geometry_violation_is_rejected(self):
        self.changed(lambda r:None,geometry=True)


if __name__=='__main__':unittest.main()
