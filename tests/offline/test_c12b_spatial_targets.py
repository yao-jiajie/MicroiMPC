import json
from pathlib import Path
import sys
import unittest
import difflib

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from design_c12b_dangerous_layout import validate_layout
from run_c12b_spatial_targets import entry,TASK,BUILD,observation_source

class SpatialTargets(unittest.TestCase):
    def setUp(self):self.task=json.loads(TASK.read_text())
    def test_spread_and_rotation(self):
        metrics=validate_layout(self.task)
        self.assertGreater(min(metrics['adjacent_danger_orientation_deg']),35)
    def test_original17_unchanged(self):
        base=json.loads(entry.original.TASK.read_text())
        self.assertEqual(self.task['targets'][:17],base['targets'])
        self.assertEqual(self.task['start'],base['start'])
    def test_depth_and_stationary_acceptance_retained(self):
        entry.validate_depth_schedule(self.task)
        for t in self.task['targets'][17:]:
            self.assertEqual(t['acceptance_mode'],'safe_stop')
            self.assertLess(t['declared_model_h_m'],-1e-5)
    def test_copied_orientation_rejected(self):
        self.task['targets'][18]['world_rotation']=self.task['targets'][17]['world_rotation']
        with self.assertRaises(AssertionError):validate_layout(self.task)
    def test_collapsed_depth_axis_rejected(self):
        for t in self.task['targets'][17:]:t['world_tcp_m'][1]=.80
        with self.assertRaises(AssertionError):validate_layout(self.task)
    def test_nonrotation_rejected(self):
        self.task['targets'][17]['world_rotation'][0][0]+=0.01
        with self.assertRaises(AssertionError):validate_layout(self.task)
    def test_observation_extension_keeps_optimizer_source(self):
        path=BUILD/'source/main.cpp'
        if not path.exists():self.skipTest('requires verified local QP20 experiment build')
        original=path.read_text();extended=observation_source(original)
        changes=[(a,b,c,d,e) for a,b,c,d,e in difflib.SequenceMatcher(None,original.splitlines(),extended.splitlines()).get_opcodes() if a!='equal']
        self.assertEqual(sum(c-b for _,b,c,d,e in changes),3)
        self.assertTrue(all(c-b==e-d for _,b,c,d,e in changes))
        for _,b,c,d,e in changes:
            for line in original.splitlines()[b:c]:
                self.assertTrue('dangerous_maximum_cycles_per_target' in line or 'target_maximum=dangerous?' in line)

if __name__=='__main__':unittest.main()
