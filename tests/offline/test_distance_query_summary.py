import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
from benchmark_distance_queries import summarize


class QuerySummaryTest(unittest.TestCase):
    def report(self):
        return {'identity_mismatches':0,'max_clearance_error_m':0,'max_gradient_error':0,
                'batches':300,'poses':38400,'timings':[
                    {'repeat':i,'baseline':{'total_ms':100.,'max_batch_ms':2.},
                     'optimized':{'total_ms':89.,'max_batch_ms':3.}} for i in range(3)]}

    def test_mean_gain_does_not_hide_worse_maximum(self):
        result=summarize(self.report())
        self.assertAlmostEqual(result['latency_reduction_fraction'],.11)
        self.assertEqual(result['baseline_max_batch_ms'],2.)
        self.assertEqual(result['optimized_max_batch_ms'],3.)

    def test_reject_query_changes_and_incomplete_repeats(self):
        base=self.report()
        for key in ('identity_mismatches','max_clearance_error_m','max_gradient_error'):
            report=copy.deepcopy(base);report[key]=1e-15
            with self.assertRaises(ValueError):summarize(report)
        report=copy.deepcopy(base);report['timings'][2]['repeat']=1
        with self.assertRaises(ValueError):summarize(report)
        report=copy.deepcopy(base);report['timings'].pop()
        with self.assertRaises(ValueError):summarize(report)


if __name__=='__main__':unittest.main()
