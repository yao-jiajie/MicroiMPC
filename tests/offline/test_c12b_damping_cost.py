"""Reject inconsistent damping-cost, motion, goal and collision evidence."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'tools'))
from audit_c12b_damping_cost import audit, audit_case


@unittest.skipUnless(os.environ.get('C12B_DAMPING_CASES'), 'set C12B_DAMPING_CASES to completed trials')
class DampingCostTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = Path(os.environ['C12B_DAMPING_CASES'])
        cls.trials = json.loads((cls.base/'summary.json').read_text())['trials']
        cls.nonzero = next(ROOT/t['case'] for t in cls.trials if t['cost']['weight']>0)

    def altered(self, source=None, edit=None, geometry=False):
        source = source or self.nonzero
        with tempfile.TemporaryDirectory() as temporary:
            case = Path(temporary)
            for p in source.iterdir():
                if p.is_file() and p.name not in ('result.json', 'original_command_audit.csv'):
                    (case/p.name).symlink_to(p.resolve())
            result = json.loads((source/'result.json').read_text())
            if edit: edit(result)
            (case/'result.json').write_text(json.dumps(result))
            content = (source/'original_command_audit.csv').read_text()
            if geometry:
                lines = content.splitlines(); row = lines[2].split(','); row[2] = '-0.001'
                lines[2] = ','.join(row); content = '\n'.join(lines)+'\n'
            (case/'original_command_audit.csv').write_text(content)
            with self.assertRaises(AssertionError):
                audit_case(case, maximum_cycles=json.loads((case/'request.json').read_text())['maximum_cycles_per_target'])

    def test_frozen_library_baselines_cost_moments_and_hard_gates(self):
        report = audit(self.base)
        self.assertTrue(report['audit_passed'])
        self.assertGreaterEqual(len(report['cases']), 4)
        self.assertEqual(sum(c.get('historical_command_prefix_equal', False) for c in report['cases']), 2)

    def test_omitted_damping_cost_is_rejected(self):
        self.altered(edit=lambda r: r['trace'][0]['cost_audit'].update(damping_feedback=0))

    def test_changed_cross_moment_is_rejected(self):
        self.altered(edit=lambda r: r['trace'][0]['damping_moments'].update(ja=1000))

    def test_wrong_segment_state_convention_is_rejected(self):
        self.altered(edit=lambda r: r['damping_feedback_cost'].update(state_sample='segment_end'))

    def test_reselected_goal_is_rejected(self):
        self.altered(edit=lambda r: r['segments'][0]['execution_goal_rad'].__setitem__(0, 0))

    def test_false_stop_claim_is_rejected(self):
        def change(r):
            r.update(passed=True, online_passed=True)
            r['segments'][0].update(accepted=True, settled_cycles=20)
        self.altered(source=self.base/'baseline_danger_25', edit=change)

    def test_original_geometry_failure_is_rejected(self):
        self.altered(geometry=True)


if __name__ == '__main__': unittest.main()
