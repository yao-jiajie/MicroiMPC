#!/usr/bin/env python3
"""Measure an additional geometry-query gain against all adopted optimizations."""
from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import subprocess

from run_optimized_sequence import (REPO, PRODUCT, HPIPM, TARGETS, NATIVE, read_json, write_json, sha,
                                    ensure_native, ACCELERATED_QUERY_OPTIONS, SELF_QUERY_OPTIONS,
                                    RIGID_QUERY_OPTIONS, ENVIRONMENT_QUERY_OPTIONS, GEOMETRY_QUERY_OPTIONS)
from profile_sequence_latency import system_snapshot

OPTIONS = GEOMETRY_QUERY_OPTIONS
ADOPTED = {**ACCELERATED_QUERY_OPTIONS, **SELF_QUERY_OPTIONS, **RIGID_QUERY_OPTIONS,
           **ENVIRONMENT_QUERY_OPTIONS}


def summarize_geometry(report):
    # The adjoint transform may change double rounding in Jacobian entries.
    # Distances and selected identities must still agree exactly. This is a
    # comparison allowance, never a runtime constraint or geometry allowance.
    error = report["max_gradient_error"]
    if (report["identity_mismatches"] != 0 or report["max_clearance_error_m"] != 0 or
            not math.isfinite(error) or not 0 <= error <= 1e-11):
        raise ValueError("distance/witness/Jacobian comparison failed")
    rows = report["timings"]
    if len(rows) < 3 or len({row["repeat"] for row in rows}) != len(rows):
        raise ValueError("three distinct full repetitions required")
    if report["batches"] != 3735*len(rows) or report["poses"] != 477953*len(rows):
        raise ValueError("the complete N=32, 17-target capture is required")
    base, opt = report["baseline_provider"], report["optimized_provider"]
    for provider in (base,opt):
        for key,value in ADOPTED.items():
            if provider[key] != value: raise ValueError("previously adopted option changed: "+key)
        if (provider["moving_spheres"] != 539 or provider["fixed_base_spheres"] != 67 or
                provider["self_backend"] != "shua" or provider["rows_per_link"] != 3 or
                provider["self_row_capacity"] != 12 or provider["query_workers"] != 8 or
                provider["domain_rejections"] != 0 or provider["worker_full_scene_queries"] != 0):
            raise ValueError("geometry inventory or coverage changed")
    if len(base["self_pair_inventory"]) != 12 or base["self_pair_inventory"] != opt["self_pair_inventory"]:
        raise ValueError("self-pair inventory changed")
    for key,value in OPTIONS.items():
        if base[key] is not False or opt[key] != value:
            raise ValueError("new optimization was not compared disabled/enabled")
    totals = {name:sum(row[name]["total_ms"] for row in rows) for name in ("baseline","optimized")}
    if any(not math.isfinite(t) or t <= 0 for t in totals.values()): raise ValueError("invalid query timing")
    result = {"repeats":len(rows), "batches":report["batches"], "poses":report["poses"],
              "baseline_mean_batch_ms":totals["baseline"]/report["batches"],
              "optimized_mean_batch_ms":totals["optimized"]/report["batches"],
              "latency_reduction_fraction":1-totals["optimized"]/totals["baseline"],
              "per_repeat_reductions":[1-r["optimized"]["total_ms"]/r["baseline"]["total_ms"] for r in rows],
              "baseline_max_batch_ms":max(r["baseline"]["max_batch_ms"] for r in rows),
              "optimized_max_batch_ms":max(r["optimized"]["max_batch_ms"] for r in rows),
              "identity_mismatches":report["identity_mismatches"], "max_clearance_error_m":report["max_clearance_error_m"],
              "max_gradient_error":error, "gradient_comparison_allowance":1e-11}
    for name in ("fk_seconds","selection_seconds","self_or_fallback_seconds","shua_kernel_seconds"):
        a,b=base[name],opt[name]
        if not math.isfinite(a+b) or a <= 0 or b <= 0: raise ValueError("invalid phase timing")
        result[name+"_reduction"]=1-b/a
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native-dir",type=Path,default=NATIVE)
    parser.add_argument("--output-dir",type=Path,required=True)
    parser.add_argument("--capture",type=Path,default=REPO/"build-deps/query-acceleration/queries.bin")
    parser.add_argument("--repeats",type=int,default=3)
    args=parser.parse_args()
    if args.repeats < 3: parser.error("at least three full repetitions required")
    native,output,capture=args.native_dir.resolve(),args.output_dir.resolve(),args.capture.resolve()
    output.mkdir(parents=True,exist_ok=True)
    ensure_native(native,PRODUCT,HPIPM,False)
    subprocess.run(["cmake","--build",str(native),"--target","query_replay","-j3"],cwd=REPO,check=True)
    base=read_json(capture.parent/"capture_request.json")
    base.pop("capture_query_batches",None)
    base.update(ADOPTED)
    base.update({key:False for key in OPTIONS})
    targets=read_json(TARGETS)
    captured=read_json(capture.parent/"capture_result.json")
    if (not captured["all_reached"] or base["horizon"] != 32 or len(base["targets"]) != 17 or
            base["start"] != targets["start"] or [t["position"] for t in base["targets"]] !=
            [t["position"] for t in targets["targets"]]):
        raise ValueError("capture does not cover the current full target sequence")
    manifest=read_json(Path(base["manifest"]))
    base["tiled_controls"]=str(REPO/manifest["cache_directory"]/"tiled8/tiled_controls.json")
    binary=native/"query_replay"
    identity={"native_executable_sha256":sha(binary),"native_build_inputs":read_json(native/"build_inputs.json"),
              "product_library_sha256":sha(PRODUCT/"lib/libmicroi_mpc.so"),"capture_sha256":sha(capture),
              "capture_request_sha256":sha(capture.parent/"capture_request.json"),
              "capture_result_sha256":sha(capture.parent/"capture_result.json"),"targets_sha256":sha(TARGETS),
              "script_sha256":sha(Path(__file__))}
    request={"provider":base,"overrides":OPTIONS,"capture":str(capture),"repeats":args.repeats,
             "output_json":str(output/"replay.json")}
    write_json(output/"request.json",request)
    environment=os.environ.copy()
    environment.update(OMP_NUM_THREADS="1",OPENBLAS_NUM_THREADS="1",MKL_NUM_THREADS="1")
    environment["LD_LIBRARY_PATH"]=f"{PRODUCT}/lib:{HPIPM}/lib:"+environment.get("LD_LIBRARY_PATH","")
    before=system_snapshot()
    with (output/"run.log").open("w") as log:
        subprocess.run(["bash","build-deps/run_microimpc.sh",str(binary),str(output/"request.json")],
                       cwd=REPO,env=environment,stdout=log,stderr=subprocess.STDOUT,check=True)
    ensure_native(native,PRODUCT,HPIPM,True)
    if sha(binary) != identity["native_executable_sha256"] or sha(capture) != identity["capture_sha256"]:
        raise ValueError("binary or captured input changed")
    report=read_json(output/"replay.json")
    result=summarize_geometry(report)
    write_json(output/"summary.json",{"identity":identity,"scope":report["scope"],"before":before,
        "after":system_snapshot(),"summary":result,"request_sha256":sha(output/"request.json"),
        "result_sha256":sha(output/"replay.json")})
    print(result,flush=True)
    if result["latency_reduction_fraction"] < .10: raise ValueError("additional complete query reduction below 10%")


if __name__=="__main__": main()
