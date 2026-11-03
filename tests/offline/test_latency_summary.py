"""Check strict deadlines and prevent pooling unlike measurement configurations."""
from copy import deepcopy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from summarize_n32_acceleration import pool_profiles, timings


class LatencySummaryTest(unittest.TestCase):
    def inputs(self):
        def run(variant, elapsed):
            return {"workload": "test", "horizon": 32, "variant": variant,
                    "configuration": {"mu0": .1, "split_step": 1},
                    "run": {"reached": True, "min_original_1ms_h_m": .004,
                            "trace": [{"elapsed_ms": elapsed, "qp_constraint_refinements": 0,
                                       "feasibility_restorations": 0, "qp_row_slots": 3,
                                       "qp_iterations": 8}]}}
        data = [{"request": {"query_chunk_size": 2},
                 "result": [run("hint", 14.), run("working", 14.5)]}]
        summaries = [{"groups": {f"test/N32/{name}": {"max_position_delta_rad": 0.}
                                  for name in ("hint", "working")}}]
        return data, summaries

    def test_strict_deadline_counts_equality(self):
        result = timings([14.999, 15., 15.001, 16.001], 15.)
        self.assertEqual(result["at_or_above_deadline"], 3)
        self.assertEqual(result["above_16_ms"], 1)

    def test_matching_alias_has_each_cycle_once(self):
        data, summaries = self.inputs()
        result = pool_profiles(data, summaries, {"working": "hint"}, 15.)["test/N32/hint"]
        self.assertEqual(result["samples"], 2)
        self.assertEqual(result["runs"], 2)
        self.assertEqual(result["max_ms"], 14.5)
        self.assertEqual(result["at_or_above_deadline"], 0)

    def test_different_solver_parameters_cannot_be_aliased(self):
        data, summaries = self.inputs()
        data[0]["result"][1]["configuration"]["mu0"] = .01
        with self.assertRaisesRegex(SystemExit, "different effective configurations"):
            pool_profiles(data, summaries, {"working": "hint"}, 15.)

    def test_different_query_schedules_cannot_be_pooled(self):
        data, summaries = self.inputs()
        extra = deepcopy(data[0])
        extra["request"]["query_chunk_size"] = 1
        with self.assertRaisesRegex(SystemExit, "different effective configurations"):
            pool_profiles(data + [extra], summaries * 2, {"working": "hint"}, 15.)

    def test_alias_requires_reference_in_same_workload_and_horizon(self):
        data, summaries = self.inputs()
        data[0]["result"] = data[0]["result"][1:]
        with self.assertRaisesRegex(SystemExit, "no matching reference variant"):
            pool_profiles(data, summaries, {"working": "hint"}, 15.)


if __name__ == "__main__":
    unittest.main()
