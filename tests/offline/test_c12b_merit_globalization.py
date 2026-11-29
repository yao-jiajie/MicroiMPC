"""Numerical and invariant checks of the private merit experiment."""
import copy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_merit_globalization import audit,check_globalization,read
from run_c12b_damping_latency import environment


class MeritGlobalizationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory=Path(os.environ.get('C12B_MERIT_GLOBALIZATION',ROOT/'build-deps/c12b-merit-globalization'))
        cls.fixed=read(cls.directory/'fixed_failure_combined/result.json')
        cls.line=read(cls.directory/'fixed_failure_line/result.json')
        cls.full=read(cls.directory/'full_combined/result.json')
        cls.fallback=next(t['globalization'] for t in cls.fixed['trace'] if any(e['trial']==-2 and e['accepted'] for e in t['globalization']['events']))

    def test_complete_experiment_audit(self):
        report=audit(self.directory,['legacy_control','fixed_failure_line','fixed_failure_combined','full_combined','full_line_only'])
        self.assertTrue(report['audit_passed'])
        self.assertTrue(report['legacy_exactly_reproduces_uniform40'])
        self.assertTrue(report['cases']['full_combined']['passed'])
        self.assertEqual(report['cases']['full_combined']['accepted_targets'],27)
        self.assertFalse(report['cases']['full_line_only']['passed'])
        self.assertEqual(report['line_only_ablation']['line_only_identical_prefix_cycles'],974)

    def test_direct_propagation_cost_polynomial(self):
        identity=read(self.directory/'cost_test_identity.json')
        self.assertEqual(identity['comparisons'],1120)
        for f in identity['files']:
            self.assertEqual(hashlib.sha256((ROOT/f['path']).read_bytes()).hexdigest(),f['sha256'])
        result=subprocess.run([str(self.directory/'cost_test')],env=environment(self.directory/'overlay'),capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        self.assertIn('1120',result.stdout)

    def test_failed_directions_cannot_descend_by_shortening(self):
        directions=[e for e in self.line['failed_globalization']['events'] if e['trial']==-1]
        self.assertEqual(len(directions),3)
        for d in directions:
            self.assertGreater(d['linear'],0);self.assertGreater(d['quadratic'],0);self.assertEqual(d['alpha'],0)
        self.assertEqual(self.line['cycles'],974)
        self.assertEqual(self.fixed['trace'][974]['globalization'],self.fallback)

    def test_incumbent_cannot_increase_cost(self):
        c=copy.deepcopy(self.fallback)
        next(e for e in c['events'] if e['trial']==-2)['cost']+=1
        with self.assertRaises(AssertionError):check_globalization(c)

    def test_incumbent_cannot_bypass_geometry(self):
        c=copy.deepcopy(self.fallback)
        next(e for e in c['events'] if e['trial']==-2)['h']=-.001
        with self.assertRaises(AssertionError):check_globalization(c)

    def test_incumbent_cannot_bypass_boxes(self):
        c=copy.deepcopy(self.fallback)
        next(e for e in c['events'] if e['trial']==-2)['box']=1e-7
        with self.assertRaises(AssertionError):check_globalization(c)

    def test_non_descent_direction_cannot_claim_positive_step(self):
        c=copy.deepcopy(self.line['failed_globalization']);c['events'][0]['alpha']=.5
        with self.assertRaises(AssertionError):check_globalization(c)

    def test_events_cannot_be_silently_lost(self):
        c=copy.deepcopy(self.fallback);c['dropped']=1
        with self.assertRaises(AssertionError):check_globalization(c)

    def test_accepted_line_cannot_falsify_quadratic_cost(self):
        c=copy.deepcopy(next(t['globalization'] for t in self.full['trace']
            if any(e['trial']>=0 and e['accepted'] for e in t['globalization']['events'])))
        check_globalization(c)
        next(e for e in c['events'] if e['trial']>=0 and e['accepted'])['cost']+=.001
        with self.assertRaises(AssertionError):check_globalization(c)


if __name__=='__main__':unittest.main()
