"""End-to-end checks for model-only online decisions and deferred convex audit."""
import csv
import importlib.util
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_stop_reselection import audit


@unittest.skipUnless(os.environ.get('C12B_PROVIDER_EXPERIMENT'),'set C12B_PROVIDER_EXPERIMENT to provider-online results')
class ProviderGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base=Path(os.environ['C12B_PROVIDER_EXPERIMENT'])
        cls.cases=[cls.base/'focus_once'/name for name in ('danger_25','danger_27')]
        cls.cases += [cls.base/'focus_each'/name for name in ('danger_25','danger_27')]

    def test_online_has_no_original_distance_queries_and_post_audit_has_complete_coverage(self):
        for case in self.cases:
            result=json.loads((case/'result.json').read_text())
            self.assertEqual(result['configuration']['original_geometry_policy'],'deferred')
            self.assertEqual(result['original_geometry_queries_during_online'],0)
            self.assertGreater(result['model_queries_during_online'],0)
            self.assertFalse(result['dense_audit']['original_before_commit'])
            original=result['original_geometry_audit']
            self.assertTrue(original['after_online'] and original['complete'] and original['passed'])
            self.assertEqual(original['command_samples'],result['cycles']*16)
            self.assertEqual(original['parking_samples'],sum(e['selection']['parking_samples'] for e in result['stop_updates']))
            self.assertEqual(original['queries'],original['command_samples']+original['parking_samples']+len(result['endpoint_geometry']))
            self.assertEqual(result['passed'],result['online_passed'] and original['passed'])

    def test_removing_convex_audit_preserves_commands_and_does_not_hide_unsettled_cases(self):
        for case in self.cases:
            result=json.loads((case/'result.json').read_text())
            each=case.parent.name=='focus_each'
            previous=ROOT/'build-deps/c12b-dangerous-goals'/('reselection_focus_tol8' if each else 'isolated_nearest_final')/case.name/'result.json'
            baseline=json.loads(previous.read_text())
            self.assertEqual(result['cycles'],baseline['cycles'])
            self.assertEqual(result['passed'],not each)
            self.assertEqual(result['passed'],baseline['passed'])
            for current,old in zip(result['trace'],baseline['trace']):
                for key in ('q','v','a','jerk'):self.assertEqual(current[key],old[key])
            if each:
                self.assertEqual(result['cycles'],1000)
                self.assertEqual(result['failure'],'target did not settle')

    def test_full_online_timing_includes_selection_validation_and_commit(self):
        for case in self.cases:
            result=json.loads((case/'result.json').read_text())
            self.assertEqual(len(result['cycle_attempts']),result['cycles'])
            for attempt,trace in zip(result['cycle_attempts'],result['trace']):
                self.assertTrue(attempt['committed'])
                self.assertEqual(attempt['full_online_ms'],trace['full_online_ms'])
                self.assertGreaterEqual(attempt['full_online_ms'],attempt['selection_ms']+attempt['reference_mpc_ms'])
                self.assertAlmostEqual(trace['validation_commit_ms'],attempt['full_online_ms']-attempt['selection_ms']-attempt['reference_mpc_ms'])
            self.assertIn('excludes warmup',result['online_timing_scope'])
            self.assertGreater(result['evidence_io_ms'],0)
            self.assertGreater(result['original_geometry_audit']['elapsed_ms'],0)

    def test_validator_rejects_negative_original_clearance_even_with_positive_status_flags(self):
        source=self.cases[0]
        with tempfile.TemporaryDirectory() as temporary:
            case=Path(temporary)
            for path in source.iterdir():
                if path.is_file() and path.name!='original_command_audit.csv':
                    (case/path.name).symlink_to(path.resolve())
            with (source/'original_command_audit.csv').open() as f:
                reader=csv.DictReader(f);columns=reader.fieldnames;rows=list(reader)
            rows[len(rows)//2]['environment_h_m']='-0.001'
            with (case/'original_command_audit.csv').open('w') as f:
                writer=csv.DictWriter(f,fieldnames=columns);writer.writeheader();writer.writerows(rows)
            with self.assertRaises(AssertionError):audit(case)


if __name__=='__main__':unittest.main()
