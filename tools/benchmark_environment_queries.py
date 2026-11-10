#!/usr/bin/env python3
"""Measure new environment gains against the fully adopted rigid-query baseline.

The same complete N=32, 17-target capture is replayed at least three times.
Both sides retain all preceding query optimizations. Parsing and parity checks
are outside the synchronous provider timing; FK, self queries and waits remain.
"""
import argparse
import math
import os
from pathlib import Path
import subprocess

from benchmark_distance_queries import summarize
from profile_sequence_latency import system_snapshot
from run_optimized_sequence import (REPO, PRODUCT, HPIPM, read_json, write_json, sha, ensure_native,
                                    ACCELERATED_QUERY_OPTIONS, SELF_QUERY_OPTIONS, RIGID_QUERY_OPTIONS)
from tile_bspline_controls import verify

NATIVE = REPO / "build-deps/environment-query-reproduce/native"
OPTIONS = {
    "environment_affine_bounds": True,
    "environment_world_planes": True,
    "environment_compact_keys": True,
    "environment_direct_affine": True,
    "environment_ordered_minimum": True,
    "query_chunk_size": 1,
    "field_detail_timing": False,
    "query_task_completion": True,
    "query_caller_participates": True,
}
BASELINE_OVERRIDES = {key: False for key in OPTIONS}
BASELINE_OVERRIDES["query_chunk_size"] = 2
BASELINE_OVERRIDES["field_detail_timing"] = True
ADOPTED = {**ACCELERATED_QUERY_OPTIONS, **SELF_QUERY_OPTIONS, **RIGID_QUERY_OPTIONS}


def execution_identity(request):
    ignored = {"output_json", "capture_query_batches", "tiled_controls", "vector_gradients", *ADOPTED, *OPTIONS}
    return {k: v for k, v in request.items() if k not in ignored}


def summarize_environment(report):
    result = summarize(report)
    repeats = len(report["timings"])
    if report["batches"] != 3735 * repeats or report["poses"] != 477953 * repeats:
        raise ValueError("incomplete captured N=32, 17-target replay")
    base, opt = report["baseline_provider"], report["optimized_provider"]
    for provider in (base, opt):
        if (provider["self_backend"] != "shua" or provider["rows_per_link"] != 3 or
                provider["self_row_capacity"] != 12 or provider["worker_full_scene_queries"] != 0 or
                provider["domain_rejections"] != 0 or not provider["tiled_controls"] or
                provider["query_workers"] != 8 or not provider["query_dynamic_schedule"] or
                provider["moving_spheres"] != 539 or provider["fixed_base_spheres"] != 67):
            raise ValueError("geometry model or complete coverage changed")
        for key, value in ADOPTED.items():
            if provider[key] != value:
                raise ValueError("an already adopted optimization changed: " + key)
    if base["self_pair_inventory"] != opt["self_pair_inventory"] or len(base["self_pair_inventory"]) != 12:
        raise ValueError("self pair inventory changed")
    for key, value in OPTIONS.items():
        if base[key] != BASELINE_OVERRIDES[key] or opt[key] != value:
            raise ValueError("new option must be disabled/enabled: " + key)
    for name in ("selection_seconds", "field_bound_seconds", "field_support_seconds", "self_or_fallback_seconds"):
        a, b = base[name], opt[name]
        if name.startswith("field_") and not opt["field_detail_timing"]:
            if not (math.isfinite(a) and a>0 and b==0):raise ValueError("disabled kernel timing must be reported as unmeasured")
            result[name+"_reduction"]=None
            continue
        if not (math.isfinite(a) and math.isfinite(b) and a > 0 and b > 0):
            raise ValueError("missing phase timing: " + name)
        result[name + "_reduction"] = 1 - b / a
    result["phase_scope"] = "summed worker CPU-stage wall times, not provider batch latency"
    return result


def require_gain(result):
    if result["latency_reduction_fraction"] < .20 or result["selection_seconds_reduction"] < .20:
        raise ValueError("additional complete query/environment reduction below 20%")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-request", type=Path, default=REPO/"build-deps/query-acceleration/capture_request.json")
    parser.add_argument("--capture", type=Path, default=REPO/"build-deps/query-acceleration/queries.bin")
    parser.add_argument("--output-dir", type=Path, default=REPO/"build-deps/environment-query-reproduce/validated")
    parser.add_argument("--native-dir", type=Path, default=NATIVE)
    parser.add_argument("--repeats", type=int, default=3)
    args = parser.parse_args()
    if args.repeats < 3:
        parser.error("at least three full repetitions required")
    native, output, capture = args.native_dir.resolve(), args.output_dir.resolve(), args.capture.resolve()
    output.mkdir(parents=True, exist_ok=True)
    ensure_native(native, PRODUCT, HPIPM, False)
    subprocess.run(["cmake", "--build", str(native), "--target", "query_replay", "-j3"], cwd=REPO, check=True)
    base = read_json(args.base_request)
    base.update(ADOPTED)
    base.update(BASELINE_OVERRIDES)
    base.pop("capture_query_batches", None)
    captured_request = read_json(capture.parent/"capture_request.json")
    captured = read_json(capture.parent/"capture_result.json")
    if (base["horizon"] != 32 or len(base["targets"]) != 17 or not captured["all_reached"] or
            execution_identity(base) != execution_identity(captured_request)):
        raise ValueError("capture differs from the complete control problem")
    manifest = read_json(Path(base["manifest"]))
    field = REPO/manifest["cache_directory"]/"field.json"
    tiled = field.parent/"tiled8/tiled_controls.json"
    metadata = verify(tiled, field)
    base["tiled_controls"] = str(tiled)
    identity = {"native_executable_sha256": sha(native/"query_replay"),
                "native_build_inputs": read_json(native/"build_inputs.json"),
                "product_library_sha256": sha(PRODUCT/"lib/libmicroi_mpc.so"),
                "capture_sha256": sha(capture), "capture_request_sha256": sha(capture.parent/"capture_request.json"),
                "capture_result_sha256": sha(capture.parent/"capture_result.json"),
                "manifest_sha256": sha(Path(base["manifest"])), "tiled_controls": metadata,
                "generated_kernel_sha256": {name: sha(native/name) for name in
                    ("bspline_fused_kernel.cpp", "shua_group_kernel.cpp", "shua_refit_kernel.cpp", "shua_model_kernel.cpp")},
                "script_sha256": sha(Path(__file__))}
    request = {"provider": base, "overrides": OPTIONS, "capture": str(capture), "repeats": args.repeats,
               "output_json": str(output/"replay.json")}
    write_json(output/"replay_request.json", request)
    env = os.environ.copy()
    env.update(OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
    env["LD_LIBRARY_PATH"] = f"{PRODUCT}/lib:{HPIPM}/lib:" + env.get("LD_LIBRARY_PATH", "")
    before = system_snapshot()
    with (output/"replay.log").open("w") as log:
        subprocess.run(["bash", "build-deps/run_microimpc.sh", str(native/"query_replay"), str(output/"replay_request.json")],
                       cwd=REPO, env=env, stdout=log, stderr=subprocess.STDOUT, check=True)
    after = system_snapshot()
    ensure_native(native, PRODUCT, HPIPM, True)
    if sha(native/"query_replay") != identity["native_executable_sha256"] or sha(capture) != identity["capture_sha256"]:
        raise ValueError("binary or captured input changed during measurement")
    report = read_json(output/"replay.json")
    result = summarize_environment(report)
    write_json(output/"summary.json", {"scope": report["scope"], "identity": identity,
        "before": before, "after": after, "summary": result,
        "request_sha256": sha(output/"replay_request.json"), "result_sha256": sha(output/"replay.json")})
    print(result, flush=True)
    require_gain(result)


if __name__ == "__main__":
    main()
