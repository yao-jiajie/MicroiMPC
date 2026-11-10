import copy
import sys
from pathlib import Path
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools"))
from benchmark_geometry_queries import ADOPTED, OPTIONS, summarize_geometry


class GeometryQuerySummaryTest(unittest.TestCase):
    def report(self):
        provider={**ADOPTED,"moving_spheres":539,"fixed_base_spheres":67,"self_backend":"shua",
                  "rows_per_link":3,"self_row_capacity":12,"query_workers":8,"domain_rejections":0,
                  "worker_full_scene_queries":0,"self_pair_inventory":list(range(12)),
                  **{key:False for key in OPTIONS}}
        for name in ("fk_seconds","selection_seconds","self_or_fallback_seconds","shua_kernel_seconds"):
            provider[name]=1.0
        return {"identity_mismatches":0,"max_clearance_error_m":0,"max_gradient_error":1e-15,
                "batches":11205,"poses":1433859,
                "timings":[{"repeat":i,"baseline":{"total_ms":100,"max_batch_ms":2},
                            "optimized":{"total_ms":85,"max_batch_ms":1.8}} for i in range(3)],
                "baseline_provider":provider,"optimized_provider":{**provider,**OPTIONS}}

    def test_complete_same_model_and_rounding_only_gradient_difference(self):
        result=summarize_geometry(self.report())
        self.assertAlmostEqual(result["latency_reduction_fraction"],.15)
        for key,value in (("max_gradient_error",float("nan")),("max_gradient_error",1.01e-11),
                          ("max_clearance_error_m",1e-16),("identity_mismatches",1),
                          ("batches",11204),("poses",1433858)):
            bad=self.report();bad[key]=value
            with self.subTest(key=key),self.assertRaises(ValueError): summarize_geometry(bad)

    def test_model_repetitions_and_previously_adopted_optimizations_cannot_change(self):
        for key,value in (("moving_spheres",538),("self_row_capacity",11),("domain_rejections",1),
                          ("query_caller_participates",False),("self_backend","mora")):
            bad=self.report();bad["optimized_provider"][key]=value
            with self.subTest(key=key),self.assertRaises(ValueError): summarize_geometry(bad)
        bad=self.report();bad["timings"][2]=copy.deepcopy(bad["timings"][1])
        with self.assertRaises(ValueError): summarize_geometry(bad)


if __name__=="__main__": unittest.main()
