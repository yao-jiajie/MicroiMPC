import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"tools"))
from benchmark_self_queries import OPTIONS, execution_identity, summarize_self


class SelfQuerySummaryTest(unittest.TestCase):
    def report(self):
        provider = {"self_backend": "shua", "rows_per_link": 3, "self_row_capacity": 12,
                    "worker_full_scene_queries": 0, "domain_rejections": 0, "tiled_controls": "verified.json",
                    "prefetch_bounds": True, "lazy_supports": True,
                    "self_pair_inventory": [{"link_a": 0, "link_b": i} for i in range(12)],
                    "shua_sphere_checks": 100, "self_or_fallback_seconds": 10., "shua_kernel_seconds": 8.,
                    **{k: False for k in OPTIONS}}
        optimized = copy.deepcopy(provider)
        optimized.update(OPTIONS)
        optimized.update(self_or_fallback_seconds=7., shua_kernel_seconds=5., shua_sphere_checks=80)
        return {"identity_mismatches": 0, "max_clearance_error_m": 0, "max_gradient_error": 0,
                "batches": 300, "poses": 38400, "baseline_provider": provider, "optimized_provider": optimized,
                "timings": [{"repeat": i, "baseline": {"total_ms": 100., "max_batch_ms": 2.},
                             "optimized": {"total_ms": 85., "max_batch_ms": 3.}} for i in range(3)]}

    def test_additional_gain_and_self_gain_have_distinct_scopes(self):
        result = summarize_self(self.report())
        self.assertAlmostEqual(result["latency_reduction_fraction"], .15)
        self.assertAlmostEqual(result["self_or_fallback_seconds_reduction"], .30)
        self.assertEqual(result["optimized_max_batch_ms"], 3.)

    def test_old_layout_alias_or_missing_coverage_rejected(self):
        for change in (lambda r: r["baseline_provider"].update(prefetch_bounds=False),
                       lambda r: r["optimized_provider"]["self_pair_inventory"].pop(),
                       lambda r: r["optimized_provider"].update(worker_full_scene_queries=1),
                       lambda r: r["optimized_provider"].update(shua_minimum_kernel=False)):
            report = self.report()
            change(report)
            with self.assertRaises(ValueError):
                summarize_self(report)

    def test_capture_identity_preserves_control_and_geometry_requirements(self):
        base = {"horizon": 32, "targets": [1, 2], "safe_distance_m": .030,
                "field_shift_m": .0001, "rows_per_link": 3, "self_row_capacity": 12, "scene_dir": "scene"}
        self.assertEqual(execution_identity(base), execution_identity({**base, **OPTIONS, "output_json": "elsewhere"}))
        for key, changed in (("horizon", 16), ("safe_distance_m", .020), ("rows_per_link", 2),
                             ("self_row_capacity", 11), ("field_shift_m", 0), ("scene_dir", "other"), ("targets", [1])):
            self.assertNotEqual(execution_identity(base), execution_identity({**base, key: changed}))


if __name__ == "__main__":
    unittest.main()
