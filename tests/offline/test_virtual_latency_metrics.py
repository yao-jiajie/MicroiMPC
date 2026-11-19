import sys
from pathlib import Path
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
from benchmark_virtual_latency import complete_run_metrics


class VirtualLatencyMetrics(unittest.TestCase):
    def test_a_rejected_first_cycle_is_retained(self):
        failed={'cycle':0,'elapsed_ms':19.5}
        output=complete_run_metrics({'all_reached':False,'failure':'deadline','trace':[],'failed_cycle':failed})
        self.assertFalse(output['all_reached'])
        self.assertEqual(output['cycles'],0)
        self.assertEqual(output['maximum_attempt_ms'],19.5)
        self.assertEqual(output['attempts_over_16ms'],1)
        self.assertEqual(output['failed_cycle'],failed)

    def test_an_empty_success_cannot_count_as_a_timing_pass(self):
        with self.assertRaises(ValueError):
            complete_run_metrics({'all_reached':True,'failure':'','trace':[]})


if __name__=='__main__':
    unittest.main()
