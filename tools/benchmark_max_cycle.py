#!/usr/bin/env python3
"""Compare complete MPC cycle latency, with explicit screening/adoption scopes."""
from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import shutil
import subprocess

from run_optimized_sequence import (REPO, TARGETS, HPIPM, NATIVE, PRODUCT, GEOMETRY_QUERY_OPTIONS,
                                    read_json, write_json, sha, ensure_native, native_process_command)
from profile_sequence_latency import metrics, system_snapshot

VARIANTS = {
    "baseline": {},
    "geometry_fast": GEOMETRY_QUERY_OPTIONS,
    "trust05": {"trust_region_rad": .05},
    "trust02": {"trust_region_rad": .02},
    "trust01": {"trust_region_rad": .01},
    "dual2": {"hpipm_dual_warm_start": True},
    "hot3": {"hpipm_dual_warm_start": True, "hpipm_hot_start": True},
    "state_scale": {"hpipm_state_scaling": True},
    "jerk1e8": {"weight_track_jerk": 1e-8},
    "jerk1e6": {"weight_track_jerk": 1e-6},
    "jerk1e4": {"weight_track_jerk": 1e-4},
    "full_rows": {"hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False},
    "margin10": {"hpipm_constraint_margin_m": .010},
    "margin20": {"hpipm_constraint_margin_m": .020},
    "cond24": {"hpipm_condensed_horizon": 24},
    "cond16": {"hpipm_condensed_horizon": 16},
    "seed_reuse": {"reuse_feasible_seed": True, "prediction_max_iterations": 1, "backtracking_steps": 0},
    "seed_bt1": {"reuse_feasible_seed": True, "prediction_max_iterations": 1, "backtracking_steps": 1},
    "seed_full": {"reuse_feasible_seed": True, "prediction_max_iterations": 1,
                  "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False, "backtracking_steps": 0},
    "seed_full20": {"reuse_feasible_seed": True, "prediction_max_iterations": 1,
                    "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False,
                    "max_solver_iterations": 20, "backtracking_steps": 0},
    "seed_full16": {"reuse_feasible_seed": True, "prediction_max_iterations": 1,
                    "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False,
                    "max_solver_iterations": 16, "backtracking_steps": 0},
    "terminal": {"terminal_rest": True},
    "terminal_seed": {"terminal_rest": True, "reuse_feasible_seed": True,
                      "prediction_max_iterations": 1, "backtracking_steps": 1},
    "terminal_full20": {"terminal_rest": True, "reuse_feasible_seed": True, "accept_primal_feasible_qp": True,
                        "prediction_max_iterations": 1, "backtracking_steps": 1,
                        "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False, "max_solver_iterations": 20},
    "terminal_full16": {"terminal_rest": True, "reuse_feasible_seed": True, "accept_primal_feasible_qp": True,
                        "prediction_max_iterations": 1, "backtracking_steps": 1,
                        "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False, "max_solver_iterations": 16},
    "terminal_full12": {"terminal_rest": True, "reuse_feasible_seed": True, "accept_primal_feasible_qp": True,
                        "prediction_max_iterations": 1, "backtracking_steps": 1,
                        "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False, "max_solver_iterations": 12},
    "seed_full12": {"reuse_feasible_seed": True, "prediction_max_iterations": 1,
                    "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False,
                    "max_solver_iterations": 12, "backtracking_steps": 0},
    "primal20": {"reuse_feasible_seed": True, "accept_primal_feasible_qp": True,
                 "prediction_max_iterations": 1, "backtracking_steps": 3,
                 "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False, "max_solver_iterations": 20},
    "primal16": {"reuse_feasible_seed": True, "accept_primal_feasible_qp": True,
                 "prediction_max_iterations": 1, "backtracking_steps": 3,
                 "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False, "max_solver_iterations": 16},
    "primal12": {"reuse_feasible_seed": True, "accept_primal_feasible_qp": True,
                 "prediction_max_iterations": 1, "backtracking_steps": 3,
                 "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False, "max_solver_iterations": 12},
}

for tail_steps, iteration_cap in ((4, 20), (8, 20), (12, 20), (4, 12), (8, 12), (12, 12)):
    VARIANTS[f"tail{tail_steps}_{iteration_cap}"] = {
        "reuse_feasible_seed": True, "accept_primal_feasible_qp": True,
        "prediction_max_iterations": 1, "backtracking_steps": 1,
        "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False,
        "max_solver_iterations": iteration_cap, "seed_tail_steps": tail_steps,
    }

VARIANTS["speed"] = {"hpipm_speed_mode": True}
for tail_steps, iteration_cap in ((8, 20), (12, 20), (16, 20), (8, 12), (12, 12), (16, 12)):
    VARIANTS[f"speed_tail{tail_steps}_{iteration_cap}"] = {
        "reuse_feasible_seed": True, "accept_primal_feasible_qp": True,
        "prediction_max_iterations": 1, "backtracking_steps": 1,
        "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False,
        "max_solver_iterations": iteration_cap, "seed_tail_steps": tail_steps, "hpipm_speed_mode": True,
    }

for tail_steps, iteration_cap in ((8, 20), (12, 20), (16, 20), (12, 30), (16, 30), (24, 30)):
    VARIANTS[f"budget_tail{tail_steps}_{iteration_cap}"] = {
        "reuse_feasible_seed": True, "accept_primal_feasible_qp": True,
        "prediction_max_iterations": 1, "backtracking_steps": 1,
        "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False,
        "max_solver_iterations": iteration_cap, "seed_tail_steps": tail_steps, "hpipm_speed_mode": True,
        "prediction_wall_budget_s": .015,
    }

for iteration_cap in (12, 16, 20):
    VARIANTS[f"recovered{iteration_cap}"] = {
        "terminal_rest": True, "reuse_feasible_seed": True, "accept_primal_feasible_qp": True,
        "prediction_max_iterations": 1, "backtracking_steps": 4,
        "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False,
        "max_solver_iterations": iteration_cap, "hpipm_speed_mode": True,
    }
    VARIANTS[f"recovered_budget{iteration_cap}"] = {
        **VARIANTS[f"recovered{iteration_cap}"], "prediction_wall_budget_s": .015,
    }

for iteration_cap in (8, 10, 12, 16):
    VARIANTS[f"inexact{iteration_cap}"] = {
        "accept_primal_feasible_qp": True, "hpipm_speed_mode": True,
        "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False,
        "max_solver_iterations": iteration_cap,
    }

for name, overrides in {
    "inexact16_r10": {"weight_track_jerk": 1e-10},
    "inexact16_r8": {"weight_track_jerk": 1e-8},
    "inexact16_mu001": {"hpipm_mu0": .01},
    "inexact16_mu1": {"hpipm_mu0": 1.0},
    "inexact16_cond16_r10": {"hpipm_condensed_horizon": 16, "weight_track_jerk": 1e-10},
    "inexact16_split0": {"hpipm_split_step": 0},
}.items():
    VARIANTS[name] = {**VARIANTS["inexact16"], **overrides}

for name, overrides in {
    "scp_hot16": {},
    "scp_hot14": {"max_solver_iterations": 14},
    "scp_hot20": {"max_solver_iterations": 20},
    "scp_hot_r10": {"weight_track_jerk": 1e-10},
}.items():
    VARIANTS[name] = {**VARIANTS["inexact16"], "hpipm_dual_warm_start": True,
                      "hpipm_scp_hot_start": True, **overrides}

VARIANTS["inexact16_cg"] = {**VARIANTS["inexact16"], "hpipm_constraint_generation": True,
                            "hpipm_lqr_row_hint": True}
for threshold in (.01, .1, 1.0):
    name = f"scp_wide_{threshold:g}"
    VARIANTS[name] = {**VARIANTS["scp_hot16"], "hpipm_scp_hot_start_max_violation": threshold}
VARIANTS["scp_wide_cg"] = {**VARIANTS["scp_wide_0.1"], "hpipm_constraint_generation": True,
                          "hpipm_lqr_row_hint": True}
for cap in (8,10,12,16):
    VARIANTS[f"polish{cap}"] = {**VARIANTS[f"inexact{cap}"], "hpipm_primal_polish_iterations": 32}
    VARIANTS[f"polish{cap}_128"] = {**VARIANTS[f"inexact{cap}"], "hpipm_primal_polish_iterations": 128}
    VARIANTS[f"polish{cap}_cg"] = {**VARIANTS[f"polish{cap}"], "hpipm_constraint_generation": True,
                                  "hpipm_lqr_row_hint": True}
VARIANTS["polish12_hot"] = {**VARIANTS["polish12"], "hpipm_scp_hot_start": True,
                            "hpipm_dual_warm_start": True, "hpipm_scp_hot_start_max_violation": .1}
VARIANTS["polish8_cost"] = {**VARIANTS["polish8"], "near_stationary_cost_tolerance": 1e-6}
for fraction in (.01,.1):
    label = f"{fraction:g}"
    VARIANTS[f"inset12_{label}"] = {**VARIANTS["inexact12"], "hpipm_inset_tolerance_fraction": fraction}
    VARIANTS[f"polish_inset12_{label}"] = {**VARIANTS["polish12"], "hpipm_inset_tolerance_fraction": fraction}
    VARIANTS[f"inset16_{label}"] = {**VARIANTS["inexact16"], "hpipm_inset_tolerance_fraction": fraction}
for count in (8,32,128):
    VARIANTS[f"correction{count}"] = {**VARIANTS["polish12"], "correction_projection_iterations":count,
                                      "backtracking_steps":0}
VARIANTS["correction32_bt3"] = {**VARIANTS["correction32"], "backtracking_steps":3}
for cap in (8, 10, 12):
    VARIANTS[f"polish{cap}_cost"] = {**VARIANTS[f"polish{cap}"], "near_stationary_cost_tolerance": 1e-6}
    VARIANTS[f"fast_polish{cap}_cost"] = {**VARIANTS[f"polish{cap}_cost"], **GEOMETRY_QUERY_OPTIONS}
VARIANTS["fast_polish12"] = {**VARIANTS["polish12"], **GEOMETRY_QUERY_OPTIONS}
VARIANTS["fast_polish9_cost"] = {**VARIANTS["fast_polish10_cost"], "max_solver_iterations": 9}
for cap in (8,9,10):
    VARIANTS[f"fast_polish{cap}_small"] = {**VARIANTS["fast_polish10_cost"], "max_solver_iterations":cap,
        "step_tolerance_rad":.0005,"near_stationary_cost_tolerance":1e-4}
for scale in (.03,.1):
    VARIANTS[f"fast_polish10_scale{scale:g}"] = {**VARIANTS["fast_polish10_cost"], "barrier_length_scale_m":scale}
for cap in (8,9):
    VARIANTS[f"exact_polish{cap}_small"] = {**VARIANTS[f"fast_polish{cap}_small"],
        "pose_jacobians":False,"relative_self_jacobians":False}
VARIANTS["exact_polish10_scale0.03"] = {**VARIANTS["fast_polish10_scale0.03"],
    "pose_jacobians":False,"relative_self_jacobians":False}
for cap in (8,10,12):
    VARIANTS[f"cg_polish{cap}"] = {**VARIANTS["exact_polish8_small"],"max_solver_iterations":cap,
        "hpipm_constraint_generation":True,"hpipm_lqr_row_hint":True}
VARIANTS["cg_polish8_nohint"] = {**VARIANTS["cg_polish8"],"hpipm_lqr_row_hint":False}
for cap in (4,6):
    VARIANTS[f"cg_polish{cap}"]={**VARIANTS["cg_polish8"],"max_solver_iterations":cap}
for workers in (4,6,7):
    VARIANTS[f"cg_polish8_workers{workers}"]={**VARIANTS["cg_polish8"],"query_workers":workers}
VARIANTS["exact_polish8_workers7"]={**VARIANTS["exact_polish8_small"],"query_workers":7}


def launch_command(binary, request, uclamp_min=None):
    return native_process_command(binary,request,uclamp_min)


def artifact_path(stem, suffix):
    # Dots in a parameter name belong to the stem, not to a file extension.
    return stem.with_name(stem.name + suffix)


def observed_under_budget(rows, variants, repeats, prefix_targets):
    result = {}
    for variant in variants:
        selected = [row for row in rows if row["variant"] == variant]
        complete = (not prefix_targets and repeats >= 3 and len(selected) == repeats and
                    sorted(row["repeat"] for row in selected) == list(range(repeats)))
        result[variant] = complete and all(
            row["all_reached"] and row["requested_targets"] == row["completed_targets"] == 17 and
            math.isfinite(row["maximum_all_attempts_ms"]) and 0 <= row["maximum_all_attempts_ms"] < 16
            for row in selected)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-request", type=Path,
                        default=REPO / "build-deps/horizon-clearance/constant30-final/request.json")
    parser.add_argument("--native-dir", type=Path, default=NATIVE)
    parser.add_argument("--product-prefix", type=Path, default=PRODUCT)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--variants", nargs="+", choices=VARIANTS, default=list(VARIANTS))
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--screen-targets", type=int, default=0)
    parser.add_argument("--uclamp-min", type=int, choices=range(1025), metavar="0..1024",
                        help="Linux utilization hint for this child and its threads only")
    args = parser.parse_args()
    if args.repeats < 1 or args.screen_targets < 0 or len(set(args.variants)) != len(args.variants):
        parser.error("positive repetitions, nonnegative prefix count, and distinct variants required")
    native, product = args.native_dir.resolve(), args.product_prefix.resolve()
    ensure_native(native, product, HPIPM, True)
    base = read_json(args.base_request)
    if base["horizon"] != 32 or base["safe_distance_m"] != .030 or len(base["targets"]) != 17 or \
            base.get("terminal_environment_clearance_m", .030) != .030:
        raise ValueError("this study requires the full N=32 constant-30-mm 17-target baseline")
    targets = read_json(TARGETS)
    if base["start"] != targets["start"] or [t["position"] for t in base["targets"]] != \
            [t["position"] for t in targets["targets"]]:
        raise ValueError("baseline no longer matches the current target sequence")
    if args.screen_targets > len(base["targets"]):
        parser.error("prefix exceeds target count")
    if args.screen_targets:
        base["targets"] = base["targets"][:args.screen_targets]
    base.pop("capture_query_batches", None)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    binary = native / "run_target_sequence"
    identity = {"native_executable_sha256": sha(binary), "native_build_inputs": read_json(native / "build_inputs.json"),
                "product_library_sha256": sha(product / "lib/libmicroi_mpc.so"),
                "base_request_sha256": sha(args.base_request), "benchmark_script_sha256": sha(Path(__file__)),
                "targets_sha256": sha(TARGETS), "source_manifest_sha256": sha(REPO / base["manifest"])}
    report = {"scope": "warmed offline prepare + commit (computeStep work); original-geometry 1 ms audit outside timing; no robot transport",
              "screening_prefix_targets": args.screen_targets, "identity": identity,
              "caller_cpu_affinity": sorted(os.sched_getaffinity(0)), "uclamp_min": args.uclamp_min, "runs": []}
    environment = os.environ.copy()
    environment.update(OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
    environment["LD_LIBRARY_PATH"] = f"{product}/lib:{HPIPM}/lib:" + environment.get("LD_LIBRARY_PATH", "")
    for repeat in range(args.repeats):
        order = args.variants if repeat % 2 == 0 else list(reversed(args.variants))
        for variant in order:
            stem = args.output_dir / f"{variant}_{repeat}"
            output_path = artifact_path(stem, '.json')
            request = {**base, **VARIANTS[variant], "output_json": str(output_path.resolve())}
            if args.uclamp_min is not None:
                request["capture_thread_scheduler"] = True
            request_path = stem.with_name(stem.name + "_request.json")
            write_json(request_path, request)
            output_path.unlink(missing_ok=True)
            system_before = system_snapshot()
            with artifact_path(stem, '.log').open('w') as log:
                completed = subprocess.run(launch_command(binary, request_path, args.uclamp_min),
                                           cwd=REPO, env=environment, stdout=log, stderr=subprocess.STDOUT)
            if sha(binary) != identity["native_executable_sha256"] or sha(product / "lib/libmicroi_mpc.so") != identity["product_library_sha256"]:
                raise ValueError("compiled binary changed during comparison")
            row = {"variant": variant, "repeat": repeat, "overrides": VARIANTS[variant],
                   "requested_targets": len(request["targets"]), "completed_targets": 0,
                   "request_file": str(request_path.resolve()), "request_sha256": sha(request_path),
                   "native_exit_code": completed.returncode, "system_before": system_before,
                   "system_after": system_snapshot()}
            if output_path.exists():
                result = read_json(output_path)
                if "prediction_configuration" in result:
                    effective=result["prediction_configuration"]
                    for key in ("step_tolerance_rad","near_stationary_cost_tolerance",
                                "barrier_length_scale_m","max_solver_iterations"):
                        if key in request and effective[key]!=request[key]:
                            raise ValueError("requested prediction option was not effective: "+key)
                    if "hpipm_primal_polish_iterations" in request and effective["primal_polish_iterations"]!=request["hpipm_primal_polish_iterations"]:
                        raise ValueError("requested primal polish limit was not effective")
                if args.uclamp_min is not None:
                    schedulers = result.get("thread_scheduler", [])
                    if not schedulers or any(s.get("uclamp.min") != args.uclamp_min or
                            s.get("effective uclamp.min") != args.uclamp_min for s in schedulers):
                        raise ValueError("requested utilization hint was not effective on every native thread")
                    row["thread_scheduler"] = schedulers
                if bool(completed.returncode) == result["all_reached"]:
                    raise ValueError("exit status and sequence completion disagree")
                if result["trace"]:
                    row.update(metrics(result))
                else:
                    if result["all_reached"] or result["cycles"] != 0:
                        raise ValueError("invalid empty sequence result")
                    row.update(all_reached=False, cycles=0, failure=result["failure"])
                row["completed_targets"] = sum(segment["reached"] for segment in result["segments"])
                if result["all_reached"] and [s["goal"] for s in result["segments"]] != [t["position"] for t in request["targets"]]:
                    raise ValueError("native completion does not match requested target sequence")
                times = [step["elapsed_ms"] for step in result["trace"]]
                if "failed_cycle" in result:
                    times.append(result["failed_cycle"]["elapsed_ms"])
                if any(not math.isfinite(t) or t < 0 for t in times):
                    raise ValueError("invalid attempted-cycle timing")
                row.update(attempts=len(times), maximum_all_attempts_ms=max(times),
                           result_file=str(output_path.resolve()),
                           result_sha256=sha(output_path))
            else:
                row.update(all_reached=False, failure="native process produced no result", cycles=0)
            report["runs"].append(row)
            write_json(args.output_dir / "summary.json", report)
            print(f"{variant}/{repeat}: reached={row['all_reached']} cycles={row['cycles']} "
                  f"mean/max={row.get('mean_ms',float('nan')):.3f}/{row.get('maximum_all_attempts_ms',float('nan')):.3f} ms "
                  f"{row.get('failure','')}", flush=True)
    report["observed_complete_below_16ms"] = observed_under_budget(
        report["runs"], args.variants, args.repeats, args.screen_targets)
    write_json(args.output_dir / "summary.json", report)


if __name__ == "__main__":
    main()
