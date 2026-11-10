#!/usr/bin/env python3
"""Measure additional self-query acceleration against the adopted tiled provider.

Capture parsing and parity checks stay outside C++ timing. The baseline already
uses the previous round's tiled controls, prefetch and scratch optimizations.
"""
import argparse
import os
from pathlib import Path
import subprocess

from benchmark_distance_queries import summarize
from profile_sequence_latency import system_snapshot
from run_optimized_sequence import (REPO, PRODUCT, HPIPM, read_json, write_json, sha,
                                    ensure_native, ACCELERATED_QUERY_OPTIONS, SELF_QUERY_OPTIONS, RIGID_QUERY_OPTIONS, ENVIRONMENT_QUERY_OPTIONS, BASELINE_ENVIRONMENT_OPTIONS)
from tile_bspline_controls import verify

NATIVE = REPO / "build-deps/self-query-acceleration/reproduce-native"
OPTIONS = SELF_QUERY_OPTIONS


def execution_identity(request):
    result = dict(request)
    for key in ("output_json", "capture_query_batches", "tiled_controls", "vector_gradients",
                *ACCELERATED_QUERY_OPTIONS, *OPTIONS, *RIGID_QUERY_OPTIONS, *ENVIRONMENT_QUERY_OPTIONS):
        result.pop(key, None)
    return result


def summarize_self(report):
    result = summarize(report)
    for name in ("self_or_fallback_seconds", "shua_kernel_seconds"):
        a = report["baseline_provider"][name]
        b = report["optimized_provider"][name]
        if not (a > 0 and b > 0):
            raise ValueError("missing self-query timing")
        result[name + "_reduction"] = 1 - b / a
    result["baseline_sphere_checks"] = report["baseline_provider"]["shua_sphere_checks"]
    result["optimized_sphere_checks"] = report["optimized_provider"]["shua_sphere_checks"]
    for side in ("baseline_provider", "optimized_provider"):
        p = report[side]
        if (p["self_backend"] != "shua" or p["rows_per_link"] != 3 or p["self_row_capacity"] != 12 or
                p["worker_full_scene_queries"] != 0 or p["domain_rejections"] != 0 or
                not p["tiled_controls"] or not p["prefetch_bounds"] or not p["lazy_supports"]):
            raise ValueError("baseline/model/coverage differs from the adopted provider")
    base, opt = report["baseline_provider"], report["optimized_provider"]
    if base["self_pair_inventory"] != opt["self_pair_inventory"] or len(base["self_pair_inventory"]) != 12:
        raise ValueError("self pair coverage changed")
    for key in OPTIONS:
        if base[key] or not opt[key]:
            raise ValueError("self experiment does not compare disabled/enabled options")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-request", type=Path, default=REPO/"example/python/output/optimized_sequence/request.json")
    parser.add_argument("--capture", type=Path, default=REPO/"build-deps/query-acceleration/queries.bin")
    parser.add_argument("--output-dir", type=Path, default=REPO/"build-deps/self-query-acceleration/validated")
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
    base.update(BASELINE_ENVIRONMENT_OPTIONS)
    base.update({key: False for key in RIGID_QUERY_OPTIONS})
    base.update(ACCELERATED_QUERY_OPTIONS)
    base.update({k: False for k in OPTIONS})
    base.pop("capture_query_batches", None)
    manifest = read_json(Path(base["manifest"]))
    field = REPO / manifest["cache_directory"] / "field.json"
    tiled = field.parent / "tiled8/tiled_controls.json"
    metadata = verify(tiled, field)
    base["tiled_controls"] = str(tiled)
    captured = read_json(capture.parent / "capture_result.json")
    captured_request = read_json(capture.parent / "capture_request.json")
    if (base["horizon"] != 32 or len(base["targets"]) != 17 or not captured["all_reached"] or
            execution_identity(base) != execution_identity(captured_request)):
        raise ValueError("capture does not match the complete N=32, 17-goal control problem")
    identity = {"native_executable_sha256": sha(native/"query_replay"),
                "native_build_inputs": read_json(native/"build_inputs.json"),
                "product_library_sha256": sha(PRODUCT/"lib/libmicroi_mpc.so"),
                "capture_sha256": sha(capture), "capture_request_sha256": sha(capture.parent/"capture_request.json"),
                "capture_result_sha256": sha(capture.parent/"capture_result.json"),
                "manifest_sha256": sha(Path(base["manifest"])), "tiled_controls": metadata,
                "generated_kernel_sha256": {name: sha(native/name) for name in
                    ("shua_group_kernel.cpp", "shua_refit_kernel.cpp", "shua_model_kernel.cpp")},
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
        raise ValueError("native binary or captured inputs changed during measurement")
    report = read_json(output/"replay.json")
    result = summarize_self(report)
    if report["batches"] != 3735*args.repeats or report["poses"] != 477953*args.repeats:
        raise ValueError("incomplete captured replay")
    write_json(output/"summary.json", {"scope": report["scope"], "identity": identity,
        "before": before, "after": after, "summary": result,
        "request_sha256": sha(output/"replay_request.json"), "result_sha256": sha(output/"replay.json")})
    print(result, flush=True)
    if result["latency_reduction_fraction"] < .10 or result["self_or_fallback_seconds_reduction"] < .10:
        raise ValueError("complete geometry/self query reduction below 10%")


if __name__ == "__main__":
    main()
