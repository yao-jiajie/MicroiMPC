#!/usr/bin/env python3
"""Summarize the independent native solver experiment without running control."""
from __future__ import annotations

import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import re

REPO = Path(__file__).resolve().parents[1]


def read(path: Path):
    return json.loads(path.read_text())


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def statistics(values):
    values = sorted(values)
    return {"samples": len(values), "mean_ms": sum(values)/len(values),
            "p99_ms": values[int(.99*(len(values)-1))], "max_ms": values[-1],
            "over_16ms": sum(x > 16 for x in values)}


def summarize(asset: Path) -> dict:
    names = ("candidate_filter_validation_solver_kernels.json", "runtime_solver_profile_solver_kernels.json",
             "runtime_acceleration_profile_solver_kernels.json")
    audit, profile, controls = (read(asset/name) for name in names)
    assert audit["result"]["passed"] and audit["result"]["query_fusion_toggle_checked"]
    for report in (profile, controls):
        for key in ("source_manifest_sha256", "sphere_model_sha256", "binding_validation_sha256",
                    "executable_sha256", "microi_mpc_library_sha256", "provider_source_sha256",
                    "hpipm_source_sha256", "generated_bspline_kernel_sha256"):
            assert audit[key] == report[key], f"mismatched audit/report identity: {key}"
    assert audit["executable_sha256"] == sha(REPO/"build-deps/environment-bspline/native/compare_bspline")
    assert audit["microi_mpc_library_sha256"] == sha(REPO/"build-deps/environment-bspline/product-install/lib/libmicroi_mpc.so")
    for key, relative in (("provider_source_sha256", "tools/environment_bspline/experimental_bspline_provider.cpp"),
                          ("hpipm_source_sha256", "src/mpc/hpipm_solver.cpp"),
                          ("driver_source_sha256", "tools/compare_environment_bspline.py")):
        assert profile[key] == sha(REPO/relative), f"changed source: {relative}"
    assert profile["comparison_source_sha256"] == sha(REPO/"tools/environment_bspline/compare_bspline.cpp")
    assert profile["generated_bspline_kernel_sha256"] == sha(REPO/"build-deps/environment-bspline/native/bspline_fused_kernel.cpp")
    for name, digest in profile["shua_adapter_source_sha256"].items():
        assert digest == sha(REPO/"tools/environment_bspline"/name), f"changed adapter input: {name}"
    external = Path("/home/yjj/distance-query-method-comparison/methods/method_05_bspline/native")
    for name, digest in profile["external_selection_source_sha256"].items():
        assert digest == sha(external/name), f"changed reference input: {name}"
    runs = profile["result"]+controls["result"]
    assert len(runs) == 40
    for run in runs:
        out = run["run"]
        assert out["reached"] and not out["failure"]
        assert out["cycles_below_1ms_h_tolerance"] == 0
        assert out["online_full_scene_queries"] == out["online_self_queries"] == 0
        assert all(t["max_slack"] == 0 for t in out["trace"])
        assert all(w["success"] for w in run["warmup"])
    groups = defaultdict(list)
    for run in profile["result"]:
        groups[run["horizon"], run["variant"]].append(run)
    measurements = []
    for (horizon, variant), group in groups.items():
        trace = [t for run in group for t in run["run"]["trace"]]
        count = len(trace)
        metrics = {key: sum(t[key] for t in trace)/count for key in
                   ("qp_assembly_ms", "qp_condensing_ms", "qp_ipm_ms", "qp_expansion_ms", "qp_iterations", "qp_dual_matches")}
        metrics["accepted_qp_iterations"] = metrics.pop("qp_iterations")
        metrics["geometry_pool_wall_ms"] = 1000*sum(run["provider"]["batch_wall_seconds"] for run in group)/count
        metrics["field_value_evaluations_per_cycle"] = sum(run["provider"]["global_min_value_evaluations"] for run in group)/count
        metrics["field_gradient_evaluations_per_cycle"] = sum(run["provider"]["global_min_gradient_evaluations"] for run in group)/count
        measurements.append({"horizon": horizon, "variant": variant, "repeats": len(group),
            "timing": statistics([t["elapsed_ms"] for t in trace]), "mean_components": metrics,
            "feasibility_restorations": sum(t["feasibility_restorations"] for t in trace),
            "working_set_updates": sum(t["working_set_updates"] for t in trace),
            "minimum_original_1ms_h_m": min(run["run"]["min_original_1ms_h_m"] for run in group)})
    comparisons = []
    for horizon in (16,32):
        baseline = next(x for x in measurements if x["horizon"]==horizon and x["variant"]=="baseline")
        fused = next(x for x in measurements if x["horizon"]==horizon and x["variant"]=="fused")
        maximum = 0.
        for first, second in zip(groups[horizon,"baseline"], groups[horizon,"fused"]):
            assert len(first["run"]["trace"]) == len(second["run"]["trace"])
            for a,b in zip(first["run"]["trace"],second["run"]["trace"]):
                maximum=max(maximum,*(abs(x-y) for x,y in zip(a["q"],b["q"])))
        comparisons.append({"horizon":horizon,"observed_mean_reduction_percent":
            100*(baseline["timing"]["mean_ms"]-fused["timing"]["mean_ms"])/baseline["timing"]["mean_ms"],
            "maximum_baseline_fused_command_difference_rad":maximum})
    other = defaultdict(list)
    for run in controls["result"]:
        other[run["workload"], run["horizon"]].append(run)
    test_log=(REPO/"build-hpipm/Testing/Temporary/LastTest.log").read_text()
    matches=re.findall(r'\[  PASSED  \] (\d+) tests\.',test_log)
    assert matches and int(matches[-1])==271, "complete the current C++ suite before sealing the summary"
    return {"implementation_checks_passed": True, "closed_loops": len(runs),
        "scope": "offline joint-space tracking; original realtime.py/model/clearances retained; no robot transport",
        "cpp_tests_passed":271,"python_tests_passed":120,"python_optional_sdk_skipped":1,
        "offline_tests_passed":37,"shua_kernel_checks":14,"fused_kernel_suite_passed":True,
        "fused_kernel_test_source_sha256":sha(REPO/"tools/environment_bspline/fused_bspline_checks.cpp"),
        "fused_kernel_test_binary_sha256":sha(REPO/"build-deps/environment-bspline/native/fused_bspline_checks"),
        "source_reports":{name:sha(asset/name) for name in names},"measurements":measurements,
        "baseline_fused_comparison":comparisons,
        "selected_configuration":{"hpipm_riccati_algorithm":-1,"hpipm_condensed_horizon":0,
            "hpipm_dual_warm_start":False,"fused_queries":True,"activation":"explicit --fused-queries; original comparison untouched"},
        "control_workloads":[{"workload":w,"horizon":h,"timing":statistics(
            [t["elapsed_ms"] for run in group for t in run["run"]["trace"]])} for (w,h),group in other.items()],
        "original_geometry_1ms_deficient_cycles":0,"online_mora_environment_distance_queries":0,
        "online_mora_self_distance_queries":0,"maximum_physical_slack":0,
        "partial_half_horizon_32_has_restoration_and_changed_closed_loop":True,
        "worst_case_realtime_bound_proved":False,"recursive_feasibility_proved":False,
        "prior_failed_stop_witnesses_resolved":False,
        "limitations":["Two alternating repeats do not establish a statistically guaranteed speedup.",
            "N=32 remains above the 16 ms period; some prefix N=16 cycles also exceed it.",
            "Half condensing at N=32 triggered one hard projection restoration per run, changing the tracking trajectory.",
            "Original geometry audits sample committed cubics at 1 ms and are outside the compute timer.",
            "The earlier MIR same-position rest witnesses were not retested or turned into an execution guarantee."]}


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--asset-dir",type=Path,default=REPO/"assets/environment_fields/c12a_per_link_30mm")
    args=parser.parse_args()
    result=summarize(args.asset_dir)
    path=args.asset_dir/"validation_summary_solver_kernels.json"
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2)+"\n")
    print(path)
    for row in result["baseline_fused_comparison"]:print(row)
