import copy
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from benchmark_max_cycle import artifact_path, observed_under_budget, launch_command


class MaxCycleGateTest(unittest.TestCase):
    def test_task_hint_only_wraps_the_child_command(self):
        plain = launch_command('/tmp/native', '/tmp/request.json')
        with patch('benchmark_max_cycle.shutil.which', return_value='/usr/bin/uclampset'):
            self.assertEqual(launch_command('/tmp/native', '/tmp/request.json', 512),
                             ['/usr/bin/uclampset', '-m', '512', *plain])
        for invalid in (-1, 1025, True, .5):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                launch_command('/tmp/native', '/tmp/request.json', invalid)
        with patch('benchmark_max_cycle.shutil.which', return_value=None), self.assertRaises(ValueError):
            launch_command('/tmp/native', '/tmp/request.json', 512)

    def test_decimal_parameters_keep_distinct_artifacts(self):
        stems = [Path('/tmp/scp_0.01_0'), Path('/tmp/scp_0.1_0')]
        for suffix in ('.json', '.log'):
            paths = [artifact_path(stem, suffix) for stem in stems]
            self.assertNotEqual(paths[0], paths[1])
            for stem, path in zip(stems, paths):
                self.assertEqual(str(path), str(stem)+suffix)

    def rows(self):
        return [{"variant": "candidate", "repeat": i, "all_reached": True,
                 "requested_targets": 17, "completed_targets": 17,
                 "maximum_all_attempts_ms": 15.9} for i in range(3)]

    def test_full_repeated_workload_is_required(self):
        rows = self.rows()
        self.assertTrue(observed_under_budget(rows, ["candidate"], 3, 0)["candidate"])
        for selected, repeats, prefix in ((rows, 3, 5), (rows[:1], 1, 0), (rows[:2], 3, 0),
                                         (rows + [rows[-1]], 3, 0), (rows[:2] + [rows[0]], 3, 0)):
            self.assertFalse(observed_under_budget(selected, ["candidate"], repeats, prefix)["candidate"])
        self.assertFalse(observed_under_budget(rows, ["missing"], 3, 0)["missing"])

    def test_failure_incomplete_targets_or_any_attempt_at_16ms_cannot_pass(self):
        for key, value in (("all_reached", False), ("completed_targets", 16), ("requested_targets", 5),
                           ("maximum_all_attempts_ms", 16), ("maximum_all_attempts_ms", 16.001),
                           ("maximum_all_attempts_ms", float("nan"))):
            rows = copy.deepcopy(self.rows())
            rows[1][key] = value
            with self.subTest(key=key, value=value):
                self.assertFalse(observed_under_budget(rows, ["candidate"], 3, 0)["candidate"])


if __name__ == "__main__":
    unittest.main()
