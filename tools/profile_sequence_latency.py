#!/usr/bin/env python3
"""Measure native multi-goal latency variants without changing the saved replay.

Every run keeps the original hard geometry and analytic gates. Prefix runs are
candidate screening only; adoption requires full-sequence repetitions/audits.
"""
from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import subprocess

from run_optimized_sequence import (REPO, TARGETS, NATIVE, PRODUCT, HPIPM, read_json,
                                    write_json, sha, ensure_native, verify_segments, analytic_positions)

VARIANTS = {
    "baseline": {},
    "candidate_rows4": {"candidate_row_cycles": 4},
    "reference_hint": {"hpipm_reference_row_hint": True},
    "hint10mm": {"hpipm_reference_row_hint": True, "hpipm_constraint_margin_m": .01},
    "mu001": {"hpipm_mu0": .01},
    "hint_mu001": {"hpipm_reference_row_hint": True, "hpipm_mu0": .01},
    "combined": {"candidate_row_cycles": 4, "hpipm_reference_row_hint": True},
    "backtrack1": {"backtracking_steps": 1},
    "backtrack2": {"backtracking_steps": 2},
    "backtrack3": {"backtracking_steps": 3},
    "near_stationary": {"near_stationary_cost_tolerance": 1e-7},
    "backtrack1_cost": {"backtracking_steps": 1, "near_stationary_cost_tolerance": 1e-7},
    "backtrack2_cost": {"backtracking_steps": 2, "near_stationary_cost_tolerance": 1e-7},
    "backtrack3_cost": {"backtracking_steps": 3, "near_stationary_cost_tolerance": 1e-7},
}
BASE_OPTIONS = {"candidate_row_cycles": 0, "candidate_rows_after_retry": False,
                "clearance_validation": True, "hpipm_mu0": .1, "hpipm_split_step": 1,
                "hpipm_reference_row_hint": False, "hpipm_constraint_margin_m": .005,
                "backtracking_steps": 0, "near_stationary_cost_tolerance": 0.0}


def percentile(values, fraction):
    values = sorted(values)
    rank = (len(values)-1)*fraction
    lo, hi = math.floor(rank), math.ceil(rank)
    return values[lo] + (values[hi]-values[lo])*(rank-lo)


def metrics(result):
    trace = result["trace"]
    values = [s["elapsed_ms"] for s in trace]
    if not values or any(not math.isfinite(t) or t < 0 for t in values):
        raise ValueError("missing/invalid computeStep timings")
    if result["cycles"] != len(trace):
        raise ValueError("cycle count mismatch")
    if result["all_reached"]:
        verify_segments(result)
        analytic_positions(result)
        if any(not math.isfinite(s["min_original_1ms_h_m"]) or
               not math.isfinite(s["min_model_h_m"]) or
               s["min_original_1ms_h_m"] < -1e-5 or s["min_model_h_m"] < -1e-5 or
               s["max_slack"] != 0 for s in trace):
            raise ValueError("original geometry/slack audit failed")
    return {"all_reached": result["all_reached"], "failure": result["failure"], "cycles": len(trace),
            "mean_ms": sum(values)/len(values), "p95_ms": percentile(values,.95),
            "p99_ms": percentile(values,.99), "max_ms": max(values),
            "above_16ms": sum(v>16 for v in values),
            "geometry_iterations": sum(s["geometry_iterations"] for s in trace),
            "qp_calls": sum(s["qp_calls"] for s in trace),
            "ipm_calls": sum(s["qp_ipm_calls"] for s in trace),
            "minimum_original_h_m": min(s["min_original_1ms_h_m"] for s in trace)}


def system_snapshot():
    out = {}
    for name in ("scaling_governor", "energy_performance_preference", "scaling_cur_freq"):
        p = Path("/sys/devices/system/cpu/cpu0/cpufreq")/name
        if p.exists(): out[str(p)] = p.read_text().strip()
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output-dir", type=Path, required=True)
    p.add_argument("--base-request", type=Path, default=REPO/"example/python/output/optimized_sequence/request.json")
    p.add_argument("--variants", nargs="+", choices=VARIANTS, default=list(VARIANTS))
    p.add_argument("--repeats", type=int, default=1)
    p.add_argument("--screen-targets", type=int, default=0)
    p.add_argument("--native-dir", type=Path, default=NATIVE)
    p.add_argument("--product-prefix", type=Path, default=PRODUCT)
    args = p.parse_args()
    if args.repeats<1 or args.screen_targets<0: p.error("invalid repeat/prefix count")
    native, product = args.native_dir.resolve(), args.product_prefix.resolve()
    ensure_native(native, product, HPIPM, True)
    args.output_dir.mkdir(parents=True,exist_ok=True)
    base = read_json(args.base_request)
    base.update(BASE_OPTIONS)
    configured = read_json(TARGETS)
    if base["start"] != configured["start"] or [t["position"]for t in base["targets"]] != [t["position"]for t in configured["targets"]]:
        raise ValueError("base request no longer matches the current target sequence")
    if args.screen_targets: base["targets"] = base["targets"][:args.screen_targets]
    binary = native/"run_target_sequence"
    identity = {"native_executable_sha256": sha(binary), "native_build_inputs": read_json(native/"build_inputs.json"),
                "product_library_sha256": sha(product/"lib/libmicroi_mpc.so"), "targets_sha256": sha(TARGETS),
                "source_manifest_sha256": sha(Path(base["manifest"])), "script_sha256": sha(Path(__file__))}
    report = {"scope": "offline computeStep including reference, geometry and QPs; original 1 ms audit outside timing; no robot transport",
              "screening_prefix_targets": args.screen_targets, "target_count": len(base["targets"]),
              "identity": identity, "runs": []}
    env = os.environ.copy()
    env.update(OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
    env["LD_LIBRARY_PATH"] = f"{product}/lib:{HPIPM}/lib:"+env.get("LD_LIBRARY_PATH", "")
    for repeat in range(args.repeats):
        order = args.variants if repeat%2==0 else list(reversed(args.variants))
        for name in order:
            stem = args.output_dir/f"{name}_{repeat}"
            request = {**base, **VARIANTS[name], "output_json": str(stem.with_suffix('.json').resolve())}
            request_file = stem.with_name(stem.name+"_request.json")
            write_json(request_file,request)
            before = system_snapshot()
            with stem.with_suffix('.log').open('w') as log:
                completed = subprocess.run(["bash",str(REPO/"build-deps/run_microimpc.sh"),str(binary),str(request_file)],
                                           cwd=REPO,env=env,stdout=log,stderr=subprocess.STDOUT)
            if sha(binary) != identity["native_executable_sha256"] or read_json(native/"build_inputs.json") != identity["native_build_inputs"]:
                raise ValueError("native build changed during measurement")
            result = read_json(stem.with_suffix('.json'))
            if bool(completed.returncode) == result["all_reached"]:
                raise ValueError("native exit code disagrees with run result")
            row = {"variant":name,"repeat":repeat,"overrides":VARIANTS[name],
                   "effective_options": {**BASE_OPTIONS, **VARIANTS[name]}, "request_sha256":sha(request_file),
                   "result_file":str(stem.with_suffix('.json').resolve().relative_to(REPO)),
                   "result_sha256":sha(stem.with_suffix('.json')),"before":before,"after":system_snapshot(),**metrics(result)}
            report["runs"].append(row)
            write_json(args.output_dir/"summary.json",report)
            print(f"{name} repeat={repeat}: reached={row['all_reached']} cycles={row['cycles']} "
                  f"P95/max={row['p95_ms']:.3f}/{row['max_ms']:.3f} ms >16={row['above_16ms']}",flush=True)


if __name__ == "__main__":
    main()
