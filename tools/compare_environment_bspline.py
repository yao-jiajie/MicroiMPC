#!/usr/bin/env python3
"""Build conservative selection tiles, audit them, then compare C++ MPC paths.

The baseline remains the existing MORA/HPIPM path. The experimental path uses
the sphere field for online environment queries and SHUA sphere pairs for self
collision, including nonlinear acceptance. MORA retains scene ownership and
kinematics; its self-collision backend remains available for comparisons.
Original geometry audits run outside the measured cycle. No transport is opened.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import subprocess

import numpy as np

from build_environment_bspline import EXTERNAL, NATIVE, endpoint_literals, example_safe_distance, sha
from bind_environment_bspline import BOUND_ASSET, verify_binding
from build_c12a_sphere_model import REPO, read_json, write_json
from profile_hpipm_replay import snapshot as cpu_snapshot


def block_bounds(block: np.ndarray, h: float) -> np.ndarray:
    """Coefficient minimum and three absolute derivative bounds, x/y/z."""
    derivative = []
    for axis in (2, 1, 0):
        maximum = float(np.max(np.abs(np.diff(block, axis=axis)))) if block.shape[axis] > 1 else 0.0
        derivative.append(np.nextafter(maximum/h, np.inf))
    return np.array([np.nextafter(float(block.min()), -np.inf), *derivative])


def prepare_tiles(manifest: dict, tile_size: int = 8) -> Path:
    directory = REPO/manifest["cache_directory"]
    output = directory/f"selection_tiles_{tile_size}"
    output.mkdir(exist_ok=True)
    metadata_path, data_path = output/"bounds.json", output/"bounds.float64.bin"
    identity = {"control_data_sha256": manifest["control_data_sha256"],
                "field_metadata_sha256": manifest["field_metadata_sha256"], "tile_size_controls": tile_size}
    if metadata_path.exists():
        cached = read_json(metadata_path)
        if all(cached.get(k) == v for k, v in identity.items()) and data_path.exists() and sha(data_path) == cached["data_sha256"]:
            return metadata_path
    dims = np.array(manifest["control_dimensions"])
    tile_dims = (dims-3+tile_size-1)//tile_size
    controls = np.memmap(directory/"controls.float64.bin", dtype="<f8", mode="r", shape=tuple(dims[::-1]))
    result = np.empty((*tile_dims[::-1], 4), dtype="<f8")
    for z in range(tile_dims[2]):
        for y in range(tile_dims[1]):
            for x in range(tile_dims[0]):
                first = np.array([z, y, x])*tile_size
                block = controls[tuple(slice(int(k), int(k+tile_size+3)) for k in first)]
                result[z, y, x] = block_bounds(block, manifest["resolution_m"])
        if z % 16 == 0:
            print(f"Selection tiles: z={z}/{tile_dims[2]}", flush=True)
    result.tofile(data_path)
    write_json(metadata_path, {"format": "microi_mpc.bspline_selection_tiles.v1", **identity,
        "dimensions_xyz": tile_dims.tolist(), "halo_controls": 3, "fields": ["coefficient_min_m", "abs_dx", "abs_dy", "abs_dz"],
        "data_file": data_path.name, "data_sha256": sha(data_path), "bytes": data_path.stat().st_size,
        "purpose": "point-support coefficient and derivative bounds for affine-row selection; not a physical distance certificate"})
    return metadata_path


def verified_inputs(asset: Path = BOUND_ASSET) -> dict:
    return verify_binding(asset)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "audit", "run", "profile", "self_profile", "acceleration_profile", "continuation_audit", "solver_profile", "all"))
    parser.add_argument("--asset-dir", type=Path, default=BOUND_ASSET)
    parser.add_argument("--horizons", type=int, nargs="+", default=[16, 32])
    parser.add_argument("--maximum-cycles", type=int, default=200)
    parser.add_argument("--paired-repeats", type=int, default=3)
    parser.add_argument("--workloads", nargs="+", choices=("original", "prefix", "near"), default=["original", "prefix", "near"])
    parser.add_argument("--prefix-fraction", type=float, default=.25,
                        help="explicit additional start-to-goal prefix workload; original goal is preserved")
    parser.add_argument("--query-workers", type=int, choices=range(1, 9), default=8)
    parser.add_argument("--query-chunk-size", type=int, choices=range(1, 33), default=1)
    parser.add_argument("--dynamic-queries", action="store_true")
    parser.add_argument("--completion-driven-queries", action="store_true")
    parser.add_argument("--caller-queries", action="store_true")
    parser.add_argument("--fixed-query-selection", action="store_true")
    parser.add_argument("--temporal-bounds", action="store_true")
    parser.add_argument("--seeded-selection", action="store_true")
    parser.add_argument("--query-thread-timing", action="store_true")
    parser.add_argument("--vector-supports", action="store_true")
    parser.add_argument("--pin-query-workers", action="store_true")
    parser.add_argument("--no-kinematics-reuse", action="store_true")
    parser.add_argument("--no-self-cache", action="store_true")
    parser.add_argument("--self-cache-admission", action="store_true")
    parser.add_argument("--prefix-jacobians", action="store_true")
    parser.add_argument("--rows-per-link", type=int, choices=range(1, 4), default=3)
    parser.add_argument("--self-backend", choices=("shua", "mora"), default="shua")
    parser.add_argument("--self-row-capacity", type=int)
    parser.add_argument("--no-clearance-validation", action="store_true")
    parser.add_argument("--no-shared-shua", action="store_true")
    parser.add_argument("--no-early-accept", action="store_true")
    parser.add_argument("--no-compact-qp", action="store_true")
    parser.add_argument("--no-feasibility-recovery", action="store_true")
    parser.add_argument("--continuation-audit", action="store_true")
    parser.add_argument("--continuation-audit-stride", type=int, default=64)
    parser.add_argument("--acceleration-stages", type=int, nargs="+", choices=range(5), default=list(range(5)))
    parser.add_argument("--acceleration-repeats", type=int, default=2)
    parser.add_argument("--hpipm-riccati-algorithm", type=int, choices=(-1,0,1), default=-1)
    parser.add_argument("--hpipm-condensed-horizon", type=int, default=0)
    parser.add_argument("--hpipm-mu0", type=float, default=0.)
    parser.add_argument("--hpipm-split-step", type=int, choices=(-1,0,1), default=-1)
    parser.add_argument("--hpipm-dual-warm-start", action="store_true")
    parser.add_argument("--hpipm-hot-start", action="store_true")
    parser.add_argument("--hpipm-state-scaling", action="store_true")
    parser.add_argument("--hpipm-reachable-screening", action="store_true")
    parser.add_argument("--hpipm-constraint-generation", action="store_true")
    parser.add_argument("--hpipm-reference-row-hint", action="store_true")
    parser.add_argument("--hpipm-lqr-row-hint", action="store_true")
    parser.add_argument("--hpipm-constraint-margin-mm", type=float, default=5.)
    parser.add_argument("--hpipm-constraint-max-refinements", type=int, choices=range(5), default=1)
    parser.add_argument("--hpipm-optimality-screening", action="store_true")
    parser.add_argument("--reuse-supports", action="store_true")
    parser.add_argument("--native-dir", type=Path, default=NATIVE)
    parser.add_argument("--product-prefix", type=Path, default=NATIVE.parent/"product-install")
    parser.add_argument("--hpipm-prefix", type=Path, default=REPO/"build-deps/ocs2-test/install")
    parser.add_argument("--capture-qps", type=Path, help="offline-only MessagePack dataset; capture timings are excluded from comparisons")
    parser.add_argument("--fused-queries", action="store_true")
    parser.add_argument("--solver-variants", nargs="+",
                        choices=("baseline","riccati","fused","half","quarter","four","dual","half_dual",
                                 "hot", "scaled", "reachable", "support", "combined", "screen_support",
                                 "working", "optimal", "working_optimal", "query_baseline", "query_seeded",
                                 "query_vector", "query_combined", "query_affinity", "query_all",
                                 "tail_baseline", "tail_completion", "tail_seven", "tail_six",
                                 "tail_wide10", "tail_wide15", "tail_full", "tail_reference",
                                 "latency_baseline", "latency_completion", "latency_caller", "latency_fixed",
                                 "latency_combined", "latency_reference", "latency_uncached",
                                 "latency_caller_uncached", "latency_combined_uncached",
                                 "latency_admission", "latency_admission_combined", "latency_lqr",
                                 "latency_lqr_admission", "latency_prefix", "latency_prefix_lqr",
                                 "init_baseline", "init_mu001", "init_mu01", "init_mu1",
                                 "init_split", "init_mu01_split"),
                        default=["baseline","riccati","fused","half","quarter","four","dual","half_dual"])
    parser.add_argument("--field-shift-mm", type=float, default=.1,
                        help="runtime correction in mm; sealed asset lower-bound audit remains unchanged")
    parser.add_argument("--report-tag", default="accelerated")
    parser.add_argument("--bspline-row-capacity", type=int)
    parser.add_argument("--baseline-row-capacity", type=int, default=200)
    args = parser.parse_args()
    if args.completion_driven_queries and not args.dynamic_queries:
        parser.error("completion-driven queries require --dynamic-queries")
    if args.caller_queries and (not args.dynamic_queries or not args.completion_driven_queries or args.pin_query_workers):
        parser.error("caller queries require dynamic completion and unpinned workers")
    if args.self_cache_admission and (args.no_self_cache or args.no_kinematics_reuse or args.self_backend != "shua"):
        parser.error("self cache admission requires SHUA and enabled kinematics/self row reuse")
    if args.prefix_jacobians and (args.no_kinematics_reuse or args.self_backend != "shua"):
        parser.error("prefix Jacobians require SHUA and enabled kinematics reuse")
    if not math.isfinite(args.hpipm_mu0) or args.hpipm_mu0 < 0:
        parser.error("HPIPM mu0 must be finite and nonnegative")
    native = args.native_dir.resolve()
    product = args.product_prefix.resolve()
    hpipm = args.hpipm_prefix.resolve()
    if args.capture_qps and (args.action != "solver_profile" or args.acceleration_repeats != 1):
        parser.error("QP capture requires solver_profile with one repeat; its timings include diagnostic copies")
    if args.self_row_capacity is None:
        args.self_row_capacity = 12 if args.self_backend == "shua" else 8
    if not args.report_tag.replace("_", "").isalnum():
        parser.error("report tag must contain letters, digits or underscores")
    if args.bspline_row_capacity is None:
        args.bspline_row_capacity = 6*args.rows_per_link+args.self_row_capacity
    if args.hpipm_condensed_horizon < 0 or args.hpipm_condensed_horizon > min(args.horizons):
        parser.error("condensed horizon must be between 0 and the smallest requested horizon")
    if args.continuation_audit_stride < 1 or min(args.horizons) < 1 or args.maximum_cycles < 1 or args.paired_repeats < 1 or \
            not math.isfinite(args.prefix_fraction) or not 0 < args.prefix_fraction < 1 or \
            min(args.bspline_row_capacity, args.baseline_row_capacity, args.self_row_capacity) < 1 or \
            not math.isfinite(args.field_shift_mm) or args.field_shift_mm < 0:
        parser.error("positive horizons/cycles/repeats/capacities and finite nonnegative field shift required")
    asset = args.asset_dir.resolve()
    manifest = verified_inputs(asset)
    tile_metadata = prepare_tiles(manifest)
    if args.action == "prepare":
        print(tile_metadata)
        return
    directory = REPO/manifest["query_cache_directory"]
    start, goal = endpoint_literals()
    workloads = []
    if "original" in args.workloads:
        workloads.append({"name": "original_goal", "goal": goal})
    if "prefix" in args.workloads:
        workloads.append({"name": "shared_prefix", "goal": [a+args.prefix_fraction*(b-a) for a,b in zip(start,goal)],
                          "fraction": args.prefix_fraction})
    if "near" in args.workloads:
        near = [a+args.prefix_fraction*(b-a) for a,b in zip(start,goal)]
        workloads.append({"name": "near_obstacle_hold", "start": near, "goal": near,
                          "fraction": args.prefix_fraction})
    model = read_json(REPO/manifest["sphere_model"])
    common = {"repo_root": str(REPO), "manifest": str(asset/"manifest.json"), "tile_metadata": str(tile_metadata),
        "reference_points_binary": str(directory/"query_points.float64.bin"),
        "scene_dir": str((REPO/manifest["scene"]).parent), "arm_urdf": str(REPO/model["arm_urdf"]),
        "start": start, "goal": goal, "horizons": args.horizons, "maximum_cycles": args.maximum_cycles,
        "paired_repeats": args.paired_repeats, "tolerance_m": 1e-5, "workloads": workloads,
        "query_workers": args.query_workers, "rows_per_link": args.rows_per_link,
        "query_chunk_size": args.query_chunk_size, "temporal_bounds": args.temporal_bounds,
        "query_dynamic_schedule": args.dynamic_queries,
        "query_task_completion": args.completion_driven_queries,
        "query_caller_participates": args.caller_queries,
        "fixed_query_selection": args.fixed_query_selection,
        "self_backend": args.self_backend,
        "clearance_validation": not args.no_clearance_validation,
        "shared_shua": not args.no_shared_shua,
        "hpipm_riccati_algorithm": args.hpipm_riccati_algorithm,
        "hpipm_condensed_horizon": args.hpipm_condensed_horizon,
        "hpipm_dual_warm_start": args.hpipm_dual_warm_start,
        "hpipm_hot_start": args.hpipm_hot_start,
        "hpipm_mu0": args.hpipm_mu0, "hpipm_split_step": args.hpipm_split_step,
        "hpipm_state_scaling": args.hpipm_state_scaling,
        "hpipm_reachable_screening": args.hpipm_reachable_screening,
        "hpipm_constraint_generation": args.hpipm_constraint_generation,
        "hpipm_reference_row_hint": args.hpipm_reference_row_hint,
        "hpipm_lqr_row_hint": args.hpipm_lqr_row_hint,
        "hpipm_constraint_margin_m": args.hpipm_constraint_margin_mm/1000.,
        "hpipm_constraint_max_refinements": args.hpipm_constraint_max_refinements,
        "hpipm_optimality_screening": args.hpipm_optimality_screening,
        "reuse_supports": args.reuse_supports,
        "fused_queries": args.fused_queries, "solver_variants": args.solver_variants,
        "seeded_selection": args.seeded_selection, "query_thread_timing": args.query_thread_timing,
        "vector_supports": args.vector_supports, "pin_query_workers": args.pin_query_workers,
        "early_accept": not args.no_early_accept,
        "compact_qp": not args.no_compact_qp,
        "feasibility_recovery": not args.no_feasibility_recovery,
        "continuation_audit": args.continuation_audit or args.action == "continuation_audit",
        "continuation_audit_stride": args.continuation_audit_stride,
        "acceleration_stages": args.acceleration_stages, "acceleration_repeats": args.acceleration_repeats,
        "reuse_kinematics": not args.no_kinematics_reuse,
        "reuse_self_rows": not (args.no_kinematics_reuse or args.no_self_cache),
        "self_cache_admission": args.self_cache_admission,
        "prefix_jacobians": args.prefix_jacobians,
        "field_shift_m": args.field_shift_mm*.001,
        "safe_distance_m": manifest["safe_distance_m"],
        "self_row_capacity": args.self_row_capacity,
        "bspline_row_capacity": args.bspline_row_capacity, "baseline_row_capacity": args.baseline_row_capacity}
    if args.capture_qps:
        common["capture_qps"] = str(args.capture_qps.resolve())
    for action in (["audit", "run"] if args.action == "all" else [args.action]):
        if action in ("run", "profile", "self_profile", "acceleration_profile", "continuation_audit", "solver_profile"):
            prior = read_json(asset/f"candidate_filter_validation_{args.report_tag}.json")
            if prior["source_manifest_sha256"] != sha(asset/"manifest.json") or \
                    prior["binding_validation_sha256"] != sha(asset/"binding_validation.json"):
                raise ValueError("audit the current sphere/field binding before running a comparison")
            if not prior["result"]["passed"] or prior["executable_sha256"] != sha(native/"compare_bspline") or \
                    prior["microi_mpc_library_sha256"] != sha(product/"lib/libmicroi_mpc.so"):
                raise ValueError("audit the current executable and library before running a comparison")
            if any(prior["request"].get(k) != common[k]
                   for k in ("query_workers", "query_chunk_size", "query_dynamic_schedule", "temporal_bounds", "rows_per_link", "self_row_capacity", "field_shift_m", "safe_distance_m",
                             "reuse_kinematics", "reuse_self_rows", "self_backend", "clearance_validation",
                             "shared_shua", "early_accept", "compact_qp", "feasibility_recovery", "fused_queries", "reuse_supports",
                             "seeded_selection", "query_thread_timing", "vector_supports", "pin_query_workers",
                             "query_task_completion", "query_caller_participates", "fixed_query_selection",
                             "self_cache_admission", "prefix_jacobians")):
                raise ValueError("audit the selected worker/row configuration before running")
        native_output = directory/f"{action}_comparison_{args.report_tag}_native.json"
        request = {**common, "action": action, "environment_query_mode": "pure_bspline",
                   "group_minima": action in ("run", "profile", "self_profile", "acceleration_profile", "continuation_audit", "solver_profile"),
                   "output_json": str(native_output)}
        request_path = directory/f"{action}_comparison_{args.report_tag}_request.json"
        log_path = directory/f"{action}_comparison_{args.report_tag}.log"
        write_json(request_path, request)
        print(f"Running {action}: {log_path}", flush=True)
        cpu_before = cpu_snapshot()
        with log_path.open("w") as log:
            environment = os.environ.copy()
            environment["LD_LIBRARY_PATH"] = str(hpipm/"lib") + ":" + environment.get("LD_LIBRARY_PATH", "")
            environment.update({"OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"})
            subprocess.run(["bash", str(REPO/"build-deps/run_microimpc.sh"), str(native/"compare_bspline"), str(request_path)],
                           cwd=REPO, env=environment, check=True, stdout=log, stderr=subprocess.STDOUT)
        build_inputs = read_json(native/"build_inputs.json") if (native/"build_inputs.json").exists() else None
        compiled_sources = build_inputs["sources"] if build_inputs else {}
        report = {"scope": "offline C++ experiment; default realtime.py and product geometry unchanged",
            "native_build_inputs": build_inputs,
            "cpu_before": cpu_before, "cpu_after": cpu_snapshot(),
            "action": action, "source_manifest_sha256": sha(asset/"manifest.json"),
            "sphere_model_sha256": manifest["sphere_model_sha256"],
            "binding_validation_sha256": sha(asset/"binding_validation.json"), "tile_metadata_sha256": sha(tile_metadata),
            "tile_data_sha256": read_json(tile_metadata)["data_sha256"], "request": request,
            "executable_sha256": sha(native/"compare_bspline"),
            "provider_source_sha256": compiled_sources.get("experimental_bspline_provider.cpp",
                sha(REPO/"tools/environment_bspline/experimental_bspline_provider.cpp")),
            "shua_adapter_source_sha256": {name: compiled_sources.get(name, sha(REPO/"tools/environment_bspline"/name))
                                            for name in ("shua_self_collision.h", "shua_self_collision.cpp", "shua_group_query.h",
                                                         "shua_group_query.cpp", "prepare_shua_groups.py", "CMakeLists.txt", "prepare_bspline_fused.py",
                                                         "fused_bspline_query.h", "fused_bspline_query.cpp", "fused_bspline_finish.inc",
                                                         "fused_bspline_support.inc", "query_batch_executor.h",
                                                         "experimental_bspline_provider.h", "query_thread_stats.h",
                                                         "selection_buffer.h", "repeat_admission.h")},
            "shua_source_manifest_sha256": sha(EXTERNAL/"thirdparty/shua/source_manifest.json"),
            "driver_source_sha256": sha(REPO/"tools/compare_environment_bspline.py"),
            "comparison_source_sha256": compiled_sources.get("compare_bspline.cpp",
                sha(REPO/"tools/environment_bspline/compare_bspline.cpp")),
            "runtime_source_sha256": sha(REPO/"src/runtime/prediction_geometry.cpp"),
            "hpipm_source_sha256": sha(REPO/"src/mpc/hpipm_solver.cpp"),
            "hpipm_library_sha256": sha(hpipm/"lib/libhpipm.so"),
            "blasfeo_library_sha256": sha(hpipm/"lib/libblasfeo.so"),
            "native_directory": str(native), "product_prefix": str(product), "hpipm_prefix": str(hpipm),
            "capture_dataset_sha256": sha(args.capture_qps) if args.capture_qps else None,
            "generated_bspline_kernel_sha256": sha(native/"bspline_fused_kernel.cpp"),
            "generated_shua_kernel_sha256": sha(native/"shua_group_kernel.cpp"),
            "external_selection_source_sha256": {name: sha(EXTERNAL/"methods/method_05_bspline/native"/name)
                                                   for name in ("query.cpp", "bspline.h", "coarse_rounding.h")},
            "thread_environment": {"OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"},
            "microi_mpc_library_sha256": sha(product/"lib/libmicroi_mpc.so"),
            "original_geometry_acceptance": False, "offline_original_geometry_audit": True,
            "offline_audit_scene": "independent_MORA_scene_and_query_index",
            "robot_transport_opened": False,
            "result": read_json(native_output)}
        filename = (f"candidate_filter_validation_{args.report_tag}.json" if action == "audit" else
                    f"runtime_{action}_{args.report_tag}.json" if action in ("profile", "self_profile", "acceleration_profile", "continuation_audit", "solver_profile") else f"runtime_comparison_{args.report_tag}.json")
        write_json(asset/filename, report)
        if action == "audit":
            print(json.dumps(report["result"], indent=2), flush=True)
        elif action in ("profile", "self_profile", "acceleration_profile", "continuation_audit", "solver_profile"):
            print(f"Profile saved: {asset/filename}", flush=True)
        else:
            for result in report["result"]:
                print(json.dumps({"workload": result["workload"], "horizon": result["horizon"],
                    "mora": {k:v for k,v in result["baseline"].items() if k != "trace"},
                    "bspline": {k:v for k,v in result["bspline"].items() if k != "trace"},
                    "mora_matched_capacity": {k:v for k,v in result["mora_matched_capacity"].items() if k != "trace"},
                    "paired_mora": result["paired_mora_timing"], "paired_bspline": result["paired_bspline_timing"],
                    "provider": result["provider_closed_loop"]}, indent=2), flush=True)


if __name__ == "__main__":
    main()
