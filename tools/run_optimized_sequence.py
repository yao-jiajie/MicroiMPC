#!/usr/bin/env python3
"""Chain joint targets with the independent N=32 sphere/field group.

The C++ driver owns all control cycles and keeps the same command state across
targets: start -> target 1 -> target 2 -> ... . Each target settles before the
next leg. This script configures, builds, exports analytic CSVs and opens replay.
It never opens a robot transport.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

REPO = Path(__file__).resolve().parents[1]
TARGETS = REPO / "example/python/optimized_targets.json"
ASSET = REPO / "assets/environment_fields/c12a_per_link_30mm"
PRODUCT = REPO / "build-deps/optimized-realtime/product-install"
HPIPM = REPO / "build-deps/hpipm-modern/install"
NATIVE = REPO / "build-deps/optimized-realtime/native"
OUTPUT = REPO / "example/python/output/optimized_sequence"
VIEWER = REPO / "build-deps/optimized-realtime/viewer/microi_mpc_scene_viz"
GEOMETRY_PYTHON = Path("/home/yjj/distance-query-method-comparison/.venv/bin/python")


def read_json(path: Path):
    return json.loads(path.read_text())


def write_json(path: Path, value) -> None:
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def sha(path: Path) -> str:
    value = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            value.update(block)
    return value.hexdigest()

# Explicit opt-ins of the selected independent experiment, with original
# realtime.py and all library defaults left alone.
GEOMETRY = {
    "query_workers": 8, "query_chunk_size": 2, "query_dynamic_schedule": True,
    "query_task_completion": False, "query_caller_participates": False,
    "fixed_query_selection": False, "temporal_bounds": False,
    "rows_per_link": 3, "self_row_capacity": 12, "bspline_row_capacity": 30,
    "self_backend": "shua", "shared_shua": True, "clearance_validation": True,
    "early_accept": True, "compact_qp": True, "feasibility_recovery": True,
    "reuse_kinematics": True, "reuse_self_rows": True, "self_cache_admission": False,
    "prefix_jacobians": True, "fused_queries": True, "reuse_supports": False,
    "seeded_selection": True, "vector_supports": True, "pin_query_workers": False,
    "query_thread_timing": True, "field_shift_m": .0001,
    "group_minima": True, "environment_query_mode": "pure_bspline",
}
ACCELERATED_QUERY_OPTIONS = {
    "prefetch_bounds": True, "lazy_supports": True, "fixed_query_selection": True,
    "reuse_self_rows": False, "self_cache_admission": False,
}
SELF_QUERY_OPTIONS = {
    "shua_minimum_kernel": True, "shua_paired_bounds": True,
    "shua_scalar_refit": True, "shua_sah_bvh": True,
    "borrow_jacobians": True, "inplace_rows": True,
}


# Additional query experiment. Kept separate from the already adopted options
# so the next benchmark measures an additional gain against that exact baseline.
RIGID_QUERY_OPTIONS = {
    "shua_sphere_bounds": True, "shua_tight_spheres": True,
    "dense_field_evaluation": True, "vector_field_gradient": True,
    "vector_field_weights": True, "reuse_supports": True,
    "kinematics_only": True, "batch_snapshot_check": True,
    "prefetch_supports": True, "aligned_support_rows": True, "uniform_cap_tiles": True,
}


# Additional environment round; previous optimizations remain enabled on both
# sides of its benchmark. Internal kernel timing is optional; cycle/environment
# and self stage measurements remain active.
ENVIRONMENT_QUERY_OPTIONS = {
    "environment_affine_bounds": True, "environment_world_planes": True,
    "environment_compact_keys": True, "environment_direct_affine": True,
    "environment_ordered_minimum": True, "query_chunk_size": 1,
    "field_detail_timing": False, "query_task_completion": True,
    "query_caller_participates": True,
}
BASELINE_ENVIRONMENT_OPTIONS = {key: False for key in ENVIRONMENT_QUERY_OPTIONS}
BASELINE_ENVIRONMENT_OPTIONS.update(query_chunk_size=2, field_detail_timing=True)

GEOMETRY_QUERY_OPTIONS = {"pose_jacobians": True, "vector_sphere_centers": True,
                          "relative_self_jacobians": True, "shua_near_first": True,
                          "shua_lazy_world": True, "single_minimum_seed": True,
                          "shua_fused_centers": True}

# Explicit offline candidate; the original QP and every hard acceptance gate
# remain in use. Convergence is not claimed for iteration-limited proposals.
FEASIBLE_QP_PROFILE = {
    "accept_primal_feasible_qp": True, "hpipm_speed_mode": True,
    "hpipm_constraint_generation": False, "hpipm_lqr_row_hint": False,
    "max_solver_iterations": 8, "hpipm_primal_polish_iterations": 32,
    "step_tolerance_rad": .0005, "near_stationary_cost_tolerance": 1e-4,
    "pose_jacobians": False, "relative_self_jacobians": False,
}
WORKING_SET_QP_PROFILE = {
    **FEASIBLE_QP_PROFILE, "hpipm_constraint_generation": True,
    "hpipm_lqr_row_hint": True, "query_workers": 7,
}
# Command-only transfer of the feedback solver's feasible-seed/checkpoint
# mechanism. Keeps MIR regeneration, the eight-iteration QP cap and all gates.
# The optional Riccati arithmetic did not complete the full target sequence.
OPENLOOP_RECOVERY_QP_PROFILE = {
    **WORKING_SET_QP_PROFILE, "hpipm_primal_check_after": 4,
    "hpipm_primal_check_interval": 2, "hpipm_seed_repair_iterations": 8,
}
# Explicit fixed-period offline candidate; acceptance still scans every hard
# row and the complete geometry model after the seven-iteration native solve.
OPENLOOP_LATENCY_QP_PROFILE = {**OPENLOOP_RECOVERY_QP_PROFILE, "max_solver_iterations": 7}
QP_PROFILES = {"default": {}, "feasible8": FEASIBLE_QP_PROFILE,
               "working_set8": WORKING_SET_QP_PROFILE,
               "openloop_recovery": OPENLOOP_RECOVERY_QP_PROFILE,
               "openloop_latency7": OPENLOOP_LATENCY_QP_PROFILE}


EXECUTION_PROFILES = ("legacy", "paced", "paced-rr1", "paced-rr1-residency")


def selected_execution_options(profile):
    if profile not in EXECUTION_PROFILES:
        raise ValueError("unknown offline execution profile")
    if profile == "legacy":
        return {}
    options = {"original_audit_mode": "deferred", "offline_period_s": .016,
               "query_affinity_cpus": list(range(1, 8)),
               "offline_execution_profile": profile}
    if profile != "paced":
        options.update(runtime_profile="openloop_low_latency", query_realtime_priority=1,
                       cpu_residency=profile == "paced-rr1-residency")
    return options


def verify_execution_profile(result, profile):
    if profile == "legacy":
        return
    execution, audit = result.get("offline_execution", {}), result.get("original_geometry_audit", {})
    trace = result.get("trace", [])
    if (execution.get("release_period_s") != .016 or execution.get("original_audit_mode") != "deferred" or
            not audit.get("complete") or not audit.get("passed") or audit.get("sample_period_s") != .001 or
            audit.get("samples") != 16*len(trace) or not trace or
            any("completion_from_release_ms" not in point for point in trace)):
        raise ValueError("native result did not apply fixed releases and the complete original geometry audit")
    if profile != "paced":
        rt = result.get("query_realtime", {})
        before, after = rt.get("before_restore", []), rt.get("after_restore", [])
        if (not rt.get("effective_before_restore") or rt.get("restore_errors") != 0 or rt.get("requested_priority") != 1 or
                len(before) != 7 or len(after) != 7 or
                any((p["policy"] & ~(1 << 30)) != 2 or p["priority"] != 1 for p in before) or
                any((p["policy"] & ~(1 << 30)) != 0 or p["priority"] != 0 for p in after)):
            raise ValueError("own-thread RR1 was not applied or restored")
        residency = result.get("cpu_residency", {})
        expected = profile == "paced-rr1-residency"
        if residency.get("enabled") != expected:
            raise ValueError("CPU residency does not match the explicit offline profile")
        if expected and (not residency.get("threads_joined") or residency.get("expired") or
                [p["cpu"] for p in residency.get("workers", [])] != list(range(1, 8)) or
                any(not p["timing_valid"] for p in residency.get("workers", []))):
            raise ValueError("offline CPU residency did not complete and release its resources")


def native_process_command(binary, request, uclamp_min=None):
    command=["bash",str(REPO/"build-deps/run_microimpc.sh"),str(binary),str(request)]
    if uclamp_min is not None:
        if isinstance(uclamp_min,bool) or not isinstance(uclamp_min,int) or not 0<=uclamp_min<=1024:
            raise ValueError("uclamp minimum must be an integer in [0,1024]")
        executable=shutil.which("uclampset")
        if not executable: raise ValueError("uclampset is required for the explicit task hint")
        command=[executable,"-m",str(uclamp_min),*command]
    return command


def selected_query_options(*, baseline_queries=False, baseline_self_queries=False,
                           baseline_rigid_queries=False, baseline_environment_queries=False,
                           baseline_geometry_queries=False, fast_geometry_queries=False):
    options = {key: False for key in (*SELF_QUERY_OPTIONS, *RIGID_QUERY_OPTIONS, *GEOMETRY_QUERY_OPTIONS)}
    options.update(BASELINE_ENVIRONMENT_OPTIONS)
    if not baseline_queries:
        options.update(ACCELERATED_QUERY_OPTIONS)
        if not baseline_self_queries:
            options.update(SELF_QUERY_OPTIONS)
            if not baseline_rigid_queries:
                options.update(RIGID_QUERY_OPTIONS)
                if not baseline_environment_queries:
                    options.update(ENVIRONMENT_QUERY_OPTIONS)
                    if fast_geometry_queries and not baseline_geometry_queries:
                        options.update(GEOMETRY_QUERY_OPTIONS)
    return options


def joint(values, label: str) -> list[float]:
    if not isinstance(values, list) or len(values) != 6:
        raise ValueError(f"{label} needs six joint positions [rad]")
    if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in values):
        raise ValueError(f"{label} must contain finite joint positions [rad]")
    return [float(x) for x in values]


def load_targets(path: Path) -> dict:
    data = read_json(path)
    result = {"start": joint(data["start"], "start"), "targets": []}
    if not isinstance(data.get("targets"), list) or not data["targets"]:
        raise ValueError("targets must be a nonempty list")
    for i, target in enumerate(data["targets"]):
        if not isinstance(target, dict):
            raise ValueError("each target needs name and position")
        name = target.get("name", f"target_{i + 1}")
        if not isinstance(name, str) or not name.strip():
            raise ValueError("target names must be nonempty strings")
        result["targets"].append({"name": name, "position": joint(target["position"], name)})
    for key, default in (("settle_position_rad", .001), ("settle_velocity_rad_s", .002),
                         ("settle_acceleration_rad_s2", .01)):
        value = data.get(key, default)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} must be finite and positive")
        result[key] = value
    for key, default in (("settle_cycles", 3), ("maximum_cycles_per_target", 1250)):
        value = data.get(key, default)
        if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
            raise ValueError(f"{key} must be a positive integer")
        result[key] = value
    return result


def ensure_native(native: Path, product: Path, hpipm: Path, skip: bool) -> None:
    for source in (REPO / "include/microi_mpc").rglob("*.h"):
        installed = product / source.relative_to(REPO)
        if not installed.is_file() or source.read_bytes() != installed.read_bytes():
            raise ValueError(f"public header {source.name} differs from the product prefix; rebuild a matching product before this driver")
    def current() -> bool:
        if not (native / "build_inputs.json").is_file() or not (native / "run_target_sequence").is_file():
            return False
        inputs = read_json(native / "build_inputs.json")
        if "run_target_sequence.cpp" not in inputs["sources"]:
            return False
        if inputs.get("public_headers") != {
                str(p.relative_to(REPO / "include")): sha(p)
                for p in (REPO / "include/microi_mpc").rglob("*.h")}:
            return False
        cache = {}
        for line in (native / "CMakeCache.txt").read_text().splitlines():
            if "=" in line and not line.startswith(("#", "//")):
                key, value = line.split("=", 1)
                cache[key.split(":", 1)[0]] = value
        if cache.get("microi_mpc_DIR") != str(product / "lib/cmake/microi_mpc") or \
                cache.get("MICROI_MPC_HPIPM_ROOT") != str(hpipm):
            return False
        return all(sha(REPO / "tools/environment_bspline" / name) == expected
                   for name, expected in inputs["sources"].items())

    if not skip and not current():
        subprocess.run(["bash", str(REPO / "build-deps/run_microimpc.sh"), "cmake", "-S",
                        str(REPO / "tools/environment_bspline"), "-B", str(native), "-DCMAKE_BUILD_TYPE=Release",
                        f"-Dmicroi_mpc_DIR={product}/lib/cmake/microi_mpc", f"-DMICROI_MPC_HPIPM_ROOT={hpipm}"],
                       cwd=REPO, check=True)
        subprocess.run(["cmake", "--build", str(native), "--target", "run_target_sequence", "-j3"],
                       cwd=REPO, check=True)
    if not current():
        raise ValueError("native sources or dependency prefixes changed; rerun without --skip-build")


def analytic_positions(result: dict) -> list[list[float]]:
    """Resample committed cubics; independently reject inconsistent endpoints."""
    dt = result["control_period_s"]
    points = round(dt / .001)
    if points != 16 or abs(dt - points * .001) > 1e-12:
        raise ValueError("this replay expects the 16 x 1 ms control window")
    state = {key: joint(result["initial_state"][key], key) for key in ("q", "v", "a")}
    dense = [state["q"].copy()]
    for cycle, step in enumerate(result["trace"]):
        if step["cycle"] != cycle:
            raise ValueError("trace cycles must be contiguous")
        jerk = joint(step["jerk"], "jerk")
        for sample in range(1, points + 1):
            t = sample * .001
            dense.append([state["q"][j] + state["v"][j]*t + state["a"][j]*t*t/2 + jerk[j]*t*t*t/6
                          for j in range(6)])
        predicted = {"q": dense[-1],
                     "v": [state["v"][j]+state["a"][j]*dt+jerk[j]*dt*dt/2 for j in range(6)],
                     "a": [state["a"][j]+jerk[j]*dt for j in range(6)]}
        next_state = {key: joint(step[key], key) for key in ("q", "v", "a")}
        if any(abs(predicted[key][j]-next_state[key][j]) > 1e-9 for key in state for j in range(6)):
            raise ValueError(f"analytic q/v/a endpoint mismatch at cycle {cycle}")
        state = next_state
    return dense


def verify_segments(result: dict) -> None:
    if not result["all_reached"]:
        raise ValueError(f"sequence stopped: {result['failure']}")
    if not result["segments"]:
        raise ValueError("sequence has no completed targets")
    previous = result["initial_state"]
    next_cycle = 0
    settle = result["settling"]
    for index, segment in enumerate(result["segments"]):
        if segment["index"] != index or segment["start_cycle"] != next_cycle or segment["initial_state"] != previous:
            raise ValueError("target handover changed the committed command state")
        trace = result["trace"][segment["start_cycle"]:segment["end_cycle"]]
        if not segment["reached"] or len(trace) < settle["consecutive_cycles"]:
            raise ValueError("target did not satisfy the settling window")
        if segment["final_state"] != {key: trace[-1][key] for key in ("q", "v", "a")}:
            raise ValueError("target final state differs from its committed trace")
        for step in trace[-settle["consecutive_cycles"]:]:
            if step["target_index"] != index or max(abs(a-b) for a,b in zip(step["q"],segment["goal"])) > settle["position_rad"] or \
                    max(map(abs,step["v"])) > settle["velocity_rad_s"] or max(map(abs,step["a"])) > settle["acceleration_rad_s2"]:
                raise ValueError("target switched before q/v/a settled")
        previous = segment["final_state"]
        next_cycle = segment["end_cycle"]
    if next_cycle != len(result["trace"]) or previous != result["final_state"]:
        raise ValueError("incomplete sequence boundaries")


def write_csv(path: Path, positions: list[list[float]]) -> None:
    with path.open("w") as stream:
        for q in positions:
            stream.write(",".join(format(x, ".17g") for x in q) + "\n")


def clear_replay(output: Path) -> None:
    # A failed rerun must not leave a previous successful sequence on display.
    for path in [output / "actual_1ms.csv", output / "actual_4ms.csv", output / "reference_16ms.csv",
                 output / "target_positions.csv",
                 *output.glob("target_[0-9]*_4ms.csv")]:
        path.unlink(missing_ok=True)


def export_replay(result: dict, output: Path) -> list[Path]:
    clear_replay(output)
    verify_segments(result)
    dense = analytic_positions(result)
    references = [joint(result["initial_state"]["q"], "initial reference")] + \
        [joint(step["nominal_q"], "applied reference") for step in result["trace"]]
    write_csv(output / "actual_1ms.csv", dense)
    actual = output / "actual_4ms.csv"
    write_csv(actual, dense[::4])
    reference = output / "reference_16ms.csv"
    write_csv(reference, references)
    write_csv(output / "target_positions.csv", [segment["goal"] for segment in result["segments"]])
    for segment in result["segments"]:
        path = output / f"target_{segment['index']+1:02d}_4ms.csv"
        write_csv(path, dense[segment["start_cycle"]*16:segment["end_cycle"]*16+1:4])
    return [reference, actual]


def ensure_viewer(viewer: Path, product: Path, hpipm: Path) -> None:
    if viewer != VIEWER:
        if not viewer.is_file():
            raise ValueError(f"viewer executable not found: {viewer}")
        return
    subprocess.run(["bash", str(REPO / "build-deps/run_microimpc.sh"), "cmake", "-S",
                    str(REPO / "tools/trajectory_viz"), "-B", str(viewer.parent), "-DCMAKE_BUILD_TYPE=Release",
                    f"-Dmicroi_mpc_DIR={product}/lib/cmake/microi_mpc", f"-DMICROI_MPC_HPIPM_ROOT={hpipm}"],
                   cwd=REPO, check=True)
    subprocess.run(["cmake", "--build", str(viewer.parent), "--target", "microi_mpc_scene_viz", "-j3"],
                   cwd=REPO, check=True)


def publish_replay(result: dict, request: dict, output: Path, args, product: Path, hpipm: Path) -> int:
    paths = export_replay(result, output)
    print(f"Reached {len(result['segments'])} targets; {result['cycles']} cycles, "
          f"max computeStep {result['max_cycle_ms']:.3f} ms; {output / 'actual_4ms.csv'}", flush=True)
    if args.no_viz:
        return 0
    viewer = args.viewer.resolve()
    ensure_viewer(viewer, product, hpipm)
    command = ["bash", str(REPO / "build-deps/run_microimpc.sh"), str(viewer), request["scene_dir"]]
    for path in paths:
        command.extend(["--path", str(path)])
    command.extend(["--play", "--sample-period", "0.016", "--sample-period", "0.004",
                    "--targets", str(output / "target_positions.csv"),
                    "--no-decimate", "--no-tools", "--safe", str(request["safe_distance_m"]),
                    "--trace-overlay", "--window", "1280,800"])
    print("Autoplay: Up/Down selects full reference or actual trajectory; Space pauses, R restarts.", flush=True)
    return subprocess.call(command, cwd=REPO)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--targets", type=Path, default=TARGETS, help="JSON joint target list [rad]")
    parser.add_argument("--asset-dir", type=Path, default=None, help="independent sphere/field binding")
    parser.add_argument("--horizon", type=int, default=32)
    parser.add_argument("--terminal-clearance-mm", type=float, default=None,
                        help="environment clearance at the horizon end; default retains the model's constant clearance")
    parser.add_argument("--clearance-full-steps", type=int, default=1,
                        help="leading control intervals retaining full environment clearance")
    parser.add_argument("--backtracking-steps", type=int, choices=range(5), default=3,
                        help="bounded nonlinear half-step trials after the first rejected QP candidate")
    parser.add_argument("--near-stationary-cost-tolerance", type=float, default=None,
                        help="tracking-cost allowance for a small, fully feasible prediction step")
    parser.add_argument("--qp-profile",choices=tuple(QP_PROFILES),default="default",
                        help="explicit N=32 capped feasible-proposal experiment; retains physical/geometry gates")
    parser.add_argument("--execution-profile", choices=EXECUTION_PROFILES, default="legacy",
                        help="explicit offline 16 ms releases and deferred full audit; RR1 options affect own threads only")
    parser.add_argument("--capture-cycle-scheduler", action="store_true",
                        help="diagnostic calling-thread runqueue counters, read outside measured computeStep")
    parser.add_argument("--uclamp-min",type=int,choices=range(1025),metavar="0..1024",
                        help="optional utilization hint for the native child and its threads only")
    parser.add_argument("--segment-samples", type=int, choices=(4,8,16), default=4,
                        help="geometry samples per 16 ms segment; defaults to four")
    parser.add_argument("--output-dir", type=Path, default=OUTPUT)
    parser.add_argument("--native-dir", type=Path, default=NATIVE)
    parser.add_argument("--product-prefix", type=Path, default=PRODUCT)
    parser.add_argument("--hpipm-prefix", type=Path, default=HPIPM)
    parser.add_argument("--viewer", type=Path, default=VIEWER)
    parser.add_argument("--geometry-python", type=Path,
                        default=GEOMETRY_PYTHON if GEOMETRY_PYTHON.is_file() else Path(sys.executable),
                        help="Python with the existing numpy/trimesh geometry tools")
    parser.add_argument("--skip-build", action="store_true")
    parser.add_argument("--prepare-only", action="store_true",
                        help="verify assets and write the request without executing control cycles or opening replay")
    parser.add_argument("--no-viz", action="store_true")
    parser.add_argument("--baseline-queries", action="store_true",
                        help="use the linear control layout and previous geometry scratch/cache configuration")
    parser.add_argument("--baseline-self-queries", action="store_true",
                        help="keep tiled environment queries but disable the new SHUA/row-construction optimizations")
    parser.add_argument("--baseline-rigid-queries", action="store_true",
                        help="keep the previous tiled/SHUA optimizations and disable the additional rigid/SIMD query round")
    parser.add_argument("--baseline-environment-queries", action="store_true",
                        help="retain every previous optimization, without the new environment/scheduling/timing options")
    query_round = parser.add_mutually_exclusive_group()
    query_round.add_argument("--fast-geometry-queries", action="store_true",
                        help="opt into faster complete geometry queries; full-cycle maximum is not improved")
    query_round.add_argument("--baseline-geometry-queries", action="store_true",
                        help="retain previous environment/SHUA acceleration, without the additional 10-percent query round")
    parser.add_argument("--replay-only", action="store_true", help="replay the matching saved report without solving again")
    args = parser.parse_args()
    profile=QP_PROFILES[args.qp_profile]
    if args.execution_profile != "legacy" and args.qp_profile not in ("working_set8", "openloop_recovery", "openloop_latency7"):
        parser.error("paced execution requires an explicit measured seven-lane QP profile")
    if args.qp_profile == "openloop_latency7" and args.execution_profile != "paced-rr1-residency":
        parser.error("openloop_latency7 requires the complete paced-rr1-residency offline execution profile")
    if args.near_stationary_cost_tolerance is None:
        args.near_stationary_cost_tolerance=profile.get("near_stationary_cost_tolerance",1e-7)
    if profile and (args.horizon!=32 or args.baseline_queries or args.baseline_self_queries or
                    args.baseline_rigid_queries or args.baseline_environment_queries or args.baseline_geometry_queries or
                    args.fast_geometry_queries):
        parser.error("the selected QP profile requires N=32 and its own geometry/SDK derivative configuration")
    if args.uclamp_min is not None and not shutil.which("uclampset"):
        parser.error("uclampset is required for --uclamp-min")
    if args.horizon <= 0:
        parser.error("horizon must be positive")
    if args.terminal_clearance_mm is not None and (not math.isfinite(args.terminal_clearance_mm) or args.terminal_clearance_mm < 0):
        parser.error("terminal clearance must be finite and nonnegative")
    if not math.isfinite(args.near_stationary_cost_tolerance) or args.near_stationary_cost_tolerance < 0:
        parser.error("near-stationary cost tolerance must be finite and nonnegative")
    if not 1 <= args.clearance_full_steps <= args.horizon:
        parser.error("clearance-full-steps must be within [1, horizon]")
    goals = load_targets(args.targets)
    target_data = read_json(args.targets)
    asset = (args.asset_dir or REPO / target_data.get("geometry_asset", str(ASSET))).resolve()
    print("Target chain: start -> " + " -> ".join(target["name"] for target in goals["targets"]), flush=True)
    native, product, hpipm = (p.resolve() for p in (args.native_dir, args.product_prefix, args.hpipm_prefix))
    output = args.output_dir.resolve()
    if args.replay_only:
        report = read_json(output / "report.json")
        if report["request"].get("offline_execution_profile", "legacy") != args.execution_profile:
            raise ValueError("saved report has a different offline execution profile")
        if report["targets_sha256"] != sha(args.targets) or report["request"]["horizon"] != args.horizon:
            raise ValueError("saved report does not match the target file or horizon; rerun without --replay-only")
        if report["request"].get("segment_samples",4) != args.segment_samples:
            raise ValueError("saved report has different geometry sampling; rerun without --replay-only")
        if report["source_manifest_sha256"] != sha(asset / "manifest.json"):
            raise ValueError("geometry binding changed since this trajectory was recorded")
        requested_terminal = (report["request"]["safe_distance_m"] if args.terminal_clearance_mm is None
                              else args.terminal_clearance_mm / 1000)
        if report["request"].get("terminal_environment_clearance_m", report["request"]["safe_distance_m"]) != requested_terminal:
            raise ValueError("saved report has a different clearance profile; rerun without --replay-only")
        if report["request"].get("environment_clearance_full_steps", 1) != args.clearance_full_steps:
            raise ValueError("saved report has a different full-clearance duration; rerun without --replay-only")
        verify_execution_profile(report["result"], args.execution_profile)
        return publish_replay(report["result"], report["request"], output, args, product, hpipm)
    ensure_native(native, product, hpipm, args.skip_build)
    # Reuse the existing full binding/hash verifier in its geometry environment;
    # ordinary replay/configuration stays usable with standard-library Python.
    subprocess.run([str(args.geometry_python.absolute()), str(REPO / "tools/compare_environment_bspline.py"),
                    "prepare", "--asset-dir", str(asset)], cwd=REPO, check=True)
    manifest = read_json(asset / "manifest.json")
    terminal_clearance = (manifest["safe_distance_m"] if args.terminal_clearance_mm is None
                          else args.terminal_clearance_mm / 1000)
    if terminal_clearance > manifest["safe_distance_m"]:
        raise ValueError("terminal clearance cannot exceed the model's initial clearance")
    tile_metadata = REPO / manifest["cache_directory"] / "selection_tiles_8/bounds.json"
    model = read_json(REPO / manifest["sphere_model"])
    output.mkdir(parents=True, exist_ok=True)
    request = {**GEOMETRY, **profile, **goals, "horizon": args.horizon, "segment_samples": args.segment_samples, "repo_root": str(REPO),
               "manifest": str(asset / "manifest.json"), "tile_metadata": str(tile_metadata),
               "reference_points_binary": str(REPO / manifest["query_cache_directory"] / "query_points.float64.bin"),
               "scene_dir": str((REPO / manifest["scene"]).parent), "arm_urdf": str(REPO / model["arm_urdf"]),
               "safe_distance_m": manifest["safe_distance_m"], "weight_track_jerk": 0.0,
               "terminal_environment_clearance_m": terminal_clearance,
               "environment_clearance_full_steps": args.clearance_full_steps,
               "backtracking_steps": args.backtracking_steps,
               "near_stationary_cost_tolerance": args.near_stationary_cost_tolerance,
               "output_json": str(output / "native_result.json")}
    request.update(selected_query_options(baseline_queries=args.baseline_queries,
                   baseline_self_queries=args.baseline_self_queries, baseline_rigid_queries=args.baseline_rigid_queries,
                   baseline_environment_queries=args.baseline_environment_queries,
                   baseline_geometry_queries=args.baseline_geometry_queries,
                   fast_geometry_queries=args.fast_geometry_queries or bool(profile)))
    # Keep the SDK derivative arithmetic in this capped-solve experiment.
    # The full query experiment remains separately selectable.
    request.update(profile)
    request.update(selected_execution_options(args.execution_profile))
    if args.capture_cycle_scheduler: request["capture_cycle_scheduler"] = True
    request["near_stationary_cost_tolerance"]=args.near_stationary_cost_tolerance
    if args.uclamp_min is not None: request["capture_thread_scheduler"]=True
    if not args.baseline_queries:
        field = REPO / manifest["cache_directory"] / "field.json"
        tiled = field.parent / "tiled8"
        subprocess.run([str(args.geometry_python.absolute()), str(REPO / "tools/tile_bspline_controls.py"),
                        str(field), str(tiled), "--ensure"], cwd=REPO, check=True)
        request["tiled_controls"] = str(tiled / "tiled_controls.json")
    write_json(output / "request.json", request)
    if args.prepare_only:
        return 0
    clear_replay(output)
    (output / "native_result.json").unlink(missing_ok=True)
    (output / "report.json").unlink(missing_ok=True)
    environment = os.environ.copy()
    environment["LD_LIBRARY_PATH"] = f"{product}/lib:{hpipm}/lib:" + environment.get("LD_LIBRARY_PATH", "")
    environment.update({"OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"})
    completed = subprocess.run(native_process_command(native/"run_target_sequence",output/"request.json",args.uclamp_min),
                               cwd=REPO, env=environment)
    if not (output / "native_result.json").is_file():
        raise ValueError("native sequence failed before producing a result")
    result = read_json(output / "native_result.json")
    if args.uclamp_min is not None:
        schedulers=result.get("thread_scheduler",[])
        if not schedulers or any(s.get("uclamp.min")!=args.uclamp_min or
                                s.get("effective uclamp.min")!=args.uclamp_min for s in schedulers):
            raise ValueError("requested utilization hint was not effective on every native thread")
    write_json(output / "report.json", {"request": request, "result": result,
        "targets_file": str(args.targets.resolve()), "targets_sha256": sha(args.targets),
        "native_build_inputs": read_json(native / "build_inputs.json"),
        "native_executable_sha256": sha(native / "run_target_sequence"),
        "product_library_sha256": sha(product / "lib/libmicroi_mpc.so"),
        "source_manifest_sha256": sha(asset / "manifest.json"),
        "timing_scope": "offline computeStep only; original-geometry audit and transport excluded"})
    if completed.returncode:
        raise ValueError(f"sequence failed: {result.get('failure', 'see native diagnostics')}")
    verify_execution_profile(result, args.execution_profile)
    return publish_replay(result, request, output, args, product, hpipm)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as error:
        print(f"Sequence error: {error}", file=sys.stderr)
        raise SystemExit(1)
