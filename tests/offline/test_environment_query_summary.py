import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"tools"))
from benchmark_environment_queries import (OPTIONS, execution_identity, summarize_environment, require_gain,
                                     ACCELERATED_QUERY_OPTIONS, SELF_QUERY_OPTIONS, RIGID_QUERY_OPTIONS, BASELINE_OVERRIDES)


class EnvironmentQuerySummaryTest(unittest.TestCase):
    def test_default_entry_matches_measured_options(self):
        from run_optimized_sequence import ENVIRONMENT_QUERY_OPTIONS, BASELINE_ENVIRONMENT_OPTIONS
        self.assertEqual(OPTIONS, ENVIRONMENT_QUERY_OPTIONS)
        self.assertEqual(BASELINE_OVERRIDES, BASELINE_ENVIRONMENT_OPTIONS)

    def report(self):
        base = {"self_backend": "shua", "rows_per_link": 3, "self_row_capacity": 12,
                "query_workers": 8, "query_dynamic_schedule": True, "moving_spheres": 539, "fixed_base_spheres": 67,
                "worker_full_scene_queries": 0, "domain_rejections": 0, "tiled_controls": "verified.json",
                "self_pair_inventory": [{"link_a": 0, "link_b": i} for i in range(12)],
                "shua_tree_refits": 100, "shua_sphere_checks": 1000,
                "selection_seconds": 10., "field_bound_seconds": 4., "field_support_seconds": 3.,
                "self_or_fallback_seconds": 2.,
                **ACCELERATED_QUERY_OPTIONS, **SELF_QUERY_OPTIONS, **RIGID_QUERY_OPTIONS, **BASELINE_OVERRIDES}
        opt = {**base, **OPTIONS, "shua_tree_refits": 0, "shua_sphere_checks": 500,
               "selection_seconds": 6., "field_bound_seconds": 0., "field_support_seconds": 0.}
        return {"identity_mismatches": 0, "max_clearance_error_m": 0, "max_gradient_error": 0,
                "batches": 3735*3, "poses": 477953*3, "baseline_provider": base, "optimized_provider": opt,
                "timings": [{"repeat": i, "baseline": {"total_ms": 100., "max_batch_ms": 2.},
                             "optimized": {"total_ms": 75., "max_batch_ms": 3.}} for i in range(3)]}

    def test_additional_gain_scopes_and_worse_maximum_remain_visible(self):
        result = summarize_environment(self.report())
        require_gain(result)
        self.assertAlmostEqual(result["latency_reduction_fraction"], .25)
        self.assertAlmostEqual(result["selection_seconds_reduction"], .4)
        self.assertEqual(result["optimized_max_batch_ms"], 3.)

    def test_previously_adopted_optimizations_cannot_be_counted_again(self):
        for key in {**ACCELERATED_QUERY_OPTIONS, **SELF_QUERY_OPTIONS, **RIGID_QUERY_OPTIONS}:
            r = self.report()
            r["baseline_provider"][key] = not r["baseline_provider"][key]
            with self.assertRaises(ValueError): summarize_environment(r)

    def test_full_coverage_refit_and_option_gates(self):
        for change in (lambda r: r.update(poses=512*128*3),
                       lambda r: r.update(batches=512*3),
                       lambda r: r["optimized_provider"]["self_pair_inventory"].pop(),
                       lambda r: r["optimized_provider"].update(selection_seconds=float("nan")),
                       lambda r: r["optimized_provider"].update(domain_rejections=1),
                       lambda r: r["optimized_provider"].update(kinematics_only=False),
                       lambda r: r.update(max_gradient_error=1e-16)):
            r = self.report(); change(r)
            with self.assertRaises(ValueError): summarize_environment(r)

    def test_threshold_is_twenty_percent_for_both_scopes(self):
        result = summarize_environment(self.report())
        for key in ("latency_reduction_fraction", "selection_seconds_reduction"):
            bad = {**result, key: .19999}
            with self.assertRaises(ValueError): require_gain(bad)
        require_gain({**result, "latency_reduction_fraction": .20, "selection_seconds_reduction": .20})

    def test_capture_identity_preserves_the_control_problem(self):
        base = {"horizon": 32, "safe_distance_m": .030, "rows_per_link": 3,
                "field_shift_m": .0001, "targets": [1, 2]}
        self.assertEqual(execution_identity(base), execution_identity({**base, **OPTIONS, **SELF_QUERY_OPTIONS}))
        for key, value in (("horizon", 16), ("safe_distance_m", .02), ("rows_per_link", 2),
                           ("field_shift_m", 0), ("targets", [1]),
                           ("terminal_environment_clearance_m", .020), ("environment_clearance_full_steps", 8)):
            self.assertNotEqual(execution_identity(base), execution_identity({**base, key: value}))


if __name__ == "__main__": unittest.main()
