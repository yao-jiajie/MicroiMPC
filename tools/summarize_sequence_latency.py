#!/usr/bin/env python3
"""Verify and pool complete paired multi-goal latency measurements."""
from __future__ import annotations
import argparse
from collections import Counter
from pathlib import Path
from profile_sequence_latency import metrics, percentile
from run_optimized_sequence import REPO, read_json, sha, write_json


def summarize(path: Path, selected: str):
    source = read_json(path)
    if source["screening_prefix_targets"] or source["target_count"] != 17:
        raise ValueError("adoption requires the complete 17-target workload")
    runs = [r for r in source["runs"] if r["variant"] in ("baseline", selected)]
    counts = Counter((r["variant"], r["repeat"]) for r in runs)
    repeats = {r["repeat"] for r in runs}
    if selected == "baseline" or not repeats or any(counts[v,i] != 1 for v in ("baseline", selected) for i in repeats):
        raise ValueError("missing or duplicated paired baseline/selected repetition")
    groups = {"baseline": [], selected: []}
    configurations = {}
    for run in runs:
        result_path = REPO / run["result_file"]
        if sha(result_path) != run["result_sha256"]:
            raise ValueError("recorded result hash changed")
        request_path = result_path.with_name(result_path.stem+"_request.json")
        if sha(request_path) != run["request_sha256"]:
            raise ValueError("recorded request hash changed")
        request = read_json(request_path)
        # Output locations and the declared experimental options may differ;
        # goals, physical horizon, hard geometry and all other options may not.
        comparable = {k:v for k,v in request.items() if k not in run["effective_options"] and k != "output_json"}
        if "workload" in configurations and comparable != configurations["workload"]:
            raise ValueError("workload/geometry options differ across comparison")
        configurations["workload"] = comparable
        for key,value in run["effective_options"].items():
            if request.get(key) != value:
                raise ValueError("effective option differs from recorded request")
        options = run["effective_options"]
        if run["variant"] in configurations and options != configurations[run["variant"]]:
            raise ValueError("configuration differs within pooled variant")
        configurations[run["variant"]] = options
        result = read_json(result_path)
        actual = metrics(result)
        if not actual["all_reached"] or len(result["segments"]) != 17:
            raise ValueError("failed or incomplete run cannot establish adoption")
        if [s["goal"] for s in result["segments"]] != [t["position"] for t in request["targets"]]:
            raise ValueError("recorded goals differ from request")
        if result["horizon"] != request["horizon"] or result["control_period_s"] != .016:
            raise ValueError("recorded physical horizon differs from request")
        if any(run[k] != v for k,v in actual.items()):
            raise ValueError("summary metrics differ from the recorded result")
        groups[run["variant"]].append((run,result))
    pooled = {}
    for variant, members in groups.items():
        trace = [t for run,r in members for t in r["trace"]]
        values = [t["elapsed_ms"] for t in trace]
        peak = max(((run,r,t) for run,r in members for t in r["trace"]), key=lambda x:x[2]["elapsed_ms"])
        run,result,step = peak
        segment = result["segments"][step["target_index"]]
        pooled[variant] = {"runs": len(members), "cycles":len(trace), "mean_ms":sum(values)/len(values),
            "p95_ms":percentile(values,.95), "p99_ms":percentile(values,.99), "maximum_ms":max(values),
            "above_16ms":sum(t>16 for t in values), "above_16ms_fraction":sum(t>16 for t in values)/len(values),
            "geometry_iterations":sum(t["geometry_iterations"]for t in trace),
            "qp_calls":sum(t["qp_calls"]for t in trace), "ipm_calls":sum(t["qp_ipm_calls"]for t in trace),
            "backtrack_trials":sum(t["geometry_backtracks"]for t in trace),
            "damped_cycles":sum(t["geometry_step_length"]<1 for t in trace),
            "minimum_original_environment_h_m": min(t["min_original_environment_1ms_h_m"]for t in trace if t["min_original_environment_1ms_h_m"]is not None),
            "minimum_original_self_h_m":min(t["min_original_self_1ms_h_m"]for t in trace if t["min_original_self_1ms_h_m"]is not None),
            "actual_1ms_samples_including_each_run_anchor":sum(r["cycles"]*16+1 for _,r in members),
            "original_1ms_audit_samples_in_committed_segments":sum(r["cycles"]*16 for _,r in members),
            "peak": {"repeat":run["repeat"], "cycle_1_based":step["cycle"]+1, "target":segment["name"],
                     "target_cycle_1_based":step["cycle"]-segment["start_cycle"]+1,
                     **{k:v for k,v in step.items() if k.endswith('_ms') or k in ("qp_calls","qp_ipm_calls","geometry_iterations","geometry_queries")}},
            "effective_options":configurations[variant],
            "per_run":[{k:row[k]for k in ("repeat","cycles","mean_ms","p95_ms","p99_ms","max_ms","above_16ms","result_file","result_sha256","request_sha256")}for row,_ in members]}
    source_path = path.resolve()
    source_label = source_path.relative_to(REPO) if source_path.is_relative_to(REPO) else source_path
    return {"scope":source["scope"], "selected":selected,"source_summary_sha256":sha(path),
            "source_summary":str(source_label), "identity":source["identity"],
            "workload_options":configurations["workload"],"pooled":pooled,
            "maximum_reduction_fraction":1-pooled[selected]["maximum_ms"]/pooled["baseline"]["maximum_ms"]}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("summary",type=Path)
    p.add_argument("--selected",required=True)
    p.add_argument("--output",type=Path,required=True)
    args=p.parse_args()
    report=summarize(args.summary,args.selected)
    write_json(args.output,report)
    for name,r in report["pooled"].items():
        print(f"{name}: {r['runs']} runs/{r['cycles']} cycles P95/max={r['p95_ms']:.3f}/{r['maximum_ms']:.3f} ms >16={r['above_16ms']}")

if __name__ == '__main__': main()
