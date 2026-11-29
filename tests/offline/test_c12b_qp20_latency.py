"""Evidence checks for QP20 maximum-latency trials."""
import os
import copy
from pathlib import Path
import sys
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_qp20_latency import audit,read,check_globalization_cycle


@unittest.skipUnless(os.environ.get('C12B_QP20_LATENCY'),'set C12B_QP20_LATENCY to the completed experiment')
class Qp20LatencyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory=Path(os.environ['C12B_QP20_LATENCY'])
        cls.paths={name:ROOT/'build-deps'/directory/name for directory,names in [
            ('c12b-qp20-latency',['baseline_a','metric_a','prepared_metric_a','baseline_b','prepared_metric_b']),
            ('c12b-qp20-rows-latency',['rows_a','rows_b']),('c12b-qp20-checkpoint-latency',['checkpoint_a']),
            ('c12b-qp20-combo-latency',['combo_a','combo_b','full_combo'])] for name in names}
        cls.data={name:read(path/'result.json') for name,path in cls.paths.items()}
        cls.rejected=ROOT/'build-deps/c12b-qp20-restoration-latency/eager_prebuild_a'
        cls.report=audit(list(cls.paths.values())+[cls.rejected])

    def test_all_hard_checks_merit_physical_and_original_audits(self):
        report=self.report
        self.assertTrue(report['audit_passed'])
        self.assertTrue(report['repeat_commands_exactly_equal']['combo'])
        self.assertIn(str(self.paths['full_combo'].relative_to(ROOT)),report['full_task_passed_cases'])
        self.assertLess(report['prefix_pooled_maxima_ms']['combo']['candidate'],report['prefix_pooled_maxima_ms']['combo']['baseline'])

    def test_complete_task_keeps_all_targets_and_stops(self):
        d=self.data['full_combo'];self.assertTrue(d['passed'])
        self.assertEqual(len(d['segments']),27)
        self.assertTrue(all(s['accepted'] for s in d['segments']))
        self.assertTrue(all(s['settled_cycles']>=200 for s in d['segments'][17:]))
        self.assertEqual(d['original_geometry_audit']['command_samples'],16*d['cycles'])

    def test_planned_prefix_is_not_full_task_success(self):
        for name in self.data:
            if name=='full_combo':continue
            d=self.data[name];self.assertFalse(d['passed']);self.assertEqual(d['cycles'],2050)
            self.assertEqual(d['failure'],'planned latency benchmark prefix finished')

    def test_observation_reproduces_original_commands(self):
        sealed=read(ROOT/'build-deps/c12b-merit-qp20/full_once/result.json')
        for name in ('baseline_a','baseline_b','rows_a','rows_b'):
            self.assertTrue(all(x[k]==y[k] for x,y in zip(self.data[name]['trace'],sealed['trace'])
                for k in ('q','v','a','jerk')))

    def test_preparation_keeps_metric_commands(self):
        a=self.data['metric_a'];b=self.data['prepared_metric_a']
        self.assertTrue(all(x[k]==y[k] for x,y in zip(a['trace'],b['trace']) for k in ('q','v','a','jerk')))

    def test_prepared_transition_has_accounted_startup_work(self):
        for name in ('prepared_metric_a','prepared_metric_b','rows_a','rows_b','combo_a','combo_b','full_combo'):
            d=self.data[name]
            self.assertGreater(d['latency_experiment']['startup_phase_preparation_ms'],0)
            transition=d['phase_transitions'][0]
            self.assertTrue(transition['included_in_first_cycle_work'])
            self.assertEqual(transition['before'],transition['after'])
            self.assertLess(transition['duration_ms'],1)

    def test_rejected_eager_trial_is_not_hidden(self):
        d=read(self.rejected/'result.json')
        self.assertFalse(d['passed']);self.assertTrue(d['failure'])
        self.assertEqual(sum(s['accepted'] for s in d['segments']),16)
        self.assertGreater(max(t['full_online_ms'] for t in d['cycle_attempts']),40)

    def test_repeat_maximum_is_not_cherry_picked(self):
        maxima=self.report['prefix_pooled_maxima_ms']
        self.assertEqual(maxima['prepared_metric']['candidate'],
            max(t['full_online_ms'] for name in ('prepared_metric_a','prepared_metric_b') for t in self.data[name]['cycle_attempts']))
        self.assertGreater(maxima['prepared_metric']['candidate'],maxima['prepared_metric']['baseline'])

    def test_complete_run_repeats_prefix_commands(self):
        full=self.data['full_combo']['trace'];prefix=self.data['combo_a']['trace']
        self.assertGreater(len(full),len(prefix))
        self.assertTrue(all(x[k]==y[k] for x,y in zip(prefix,full) for k in ('q','v','a','jerk')))

    def test_direction_cost_and_merit_box_penalty_are_separate(self):
        t=next(t for t in self.data['combo_a']['trace'] if any(e['trial']==-1 and
            e['proposed']-e['constant']-e['linear']-e['quadratic']>1e-5 for e in t['globalization']['events']))
        check_globalization_cycle(t['globalization'],t['merit'])
        changed=copy.deepcopy(t['globalization'])
        e=next(e for e in changed['events'] if e['trial']==-1)
        e['proposed']=e['constant']+e['linear']+e['quadratic']
        with self.assertRaises(AssertionError):check_globalization_cycle(changed,t['merit'])


if __name__=='__main__':unittest.main()
