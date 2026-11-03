#!/usr/bin/env python3
"""Summarize sealed closed-loop profiles without adding worker and pool times."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def timings(values, deadline_ms=16.):
    values = sorted(values)
    return {"samples": len(values), "mean_ms": statistics.mean(values),
            "p99_ms": values[int(.99 * (len(values) - 1))], "max_ms": values[-1],
            "above_16_ms": sum(value > 16 for value in values),
            "deadline_ms": deadline_ms,
            "at_or_above_deadline": sum(value >= deadline_ms for value in values)}


def summarize(path, baseline_variant="reachable", deadline_ms=16.):
    data = json.loads(path.read_text())
    groups = {}
    baseline = {(r["workload"], r["horizon"], r["repeat"]): r for r in data["result"]
                if r["variant"] == baseline_variant}
    for run in data["result"]:
        key = f'{run["workload"]}/N{run["horizon"]}/{run["variant"]}'
        groups.setdefault(key, []).append(run)
    result = {}
    for key, runs in groups.items():
        trace = [step for run in runs for step in run["run"]["trace"]]
        count = len(trace)
        q_difference = 0
        state_difference = {metric: 0 for metric in ("q", "v", "a", "jerk")}
        same_counts = True
        for run in runs:
            old = baseline[(run["workload"], run["horizon"], run["repeat"])]["run"]
            same_counts &= old["cycles"] == run["run"]["cycles"]
            for a, b in zip(old["trace"], run["run"]["trace"]):
                q_difference = max(q_difference, max(abs(x - y) for x, y in zip(a["q"], b["q"])))
                for metric in state_difference:
                    if metric in a and metric in b:
                        state_difference[metric] = max(state_difference[metric],
                            max(abs(x-y) for x,y in zip(a[metric], b[metric])))
        result[key] = {
            **timings([step["elapsed_ms"] for step in trace], deadline_ms),
            "runs": len(runs), "all_reached": all(run["run"]["reached"] for run in runs),
            "warmup_success": all(step["success"] for run in runs for step in run["warmup"]),
            "same_cycle_count": same_counts, "max_position_delta_rad": q_difference,
            "max_command_deltas": state_difference,
            "original_geometry_min_h_m": min(run["run"]["min_original_1ms_h_m"] for run in runs),
            "cycles_below_original_tolerance": sum(run["run"]["cycles_below_1ms_h_tolerance"] for run in runs),
            "online_full_scene_queries": sum(run["run"]["online_full_scene_queries"] for run in runs),
            "online_self_queries": sum(run["run"]["online_self_queries"] for run in runs),
            "max_slack": max(step["max_slack"] for step in trace),
            "restorations": sum(step["feasibility_restorations"] for step in trace),
            "ipm_calls": sum(step["qp_ipm_calls"] for step in trace),
            "constraint_refinements": sum(step["qp_constraint_refinements"] for step in trace),
            "full_fallbacks": sum(step["qp_full_fallbacks"] for step in trace),
            "optimality_seeds": sum(step["qp_optimality_seeds"] for step in trace),
            "mean_rows": statistics.mean(step["qp_row_slots"] for step in trace),
            "assembly_mean_ms": statistics.mean(step["qp_assembly_ms"] for step in trace),
            "ipm_mean_ms": statistics.mean(step["qp_ipm_ms"] for step in trace),
            "selection_mean_ms": statistics.mean(step["qp_constraint_selection_ms"] for step in trace),
            "scan_mean_ms": statistics.mean(step["qp_constraint_scan_ms"] for step in trace),
            "geometry_pool_mean_ms": 1000 * sum(run["provider"]["batch_wall_seconds"] for run in runs) / count,
            "worker_finish_spread_per_cycle_ms":
                1000 * sum(run["provider"]["batch_finish_spread_seconds"] for run in runs) / count,
            "field_values_per_cycle": sum(run["provider"]["global_min_value_evaluations"] for run in runs) / count,
            "temporal_improved_bounds": sum(run["provider"]["temporal_improved_bounds"] for run in runs),
            "cpu_before": data.get("cpu_before"), "cpu_after": data.get("cpu_after"),
        }
        for metric in ("geometry_batch_ms", "geometry_finish_spread_ms", "geometry_critical_fk_ms",
                       "geometry_critical_environment_ms", "geometry_critical_self_ms", "geometry_critical_cpu_ms",
                       "geometry_critical_work_ms", "geometry_critical_wake_ms", "main_thread_cpu_ms"):
            if all(metric in step for step in trace):
                result[key][metric] = timings([step[metric] for step in trace], deadline_ms)
        for metric in ("geometry_caller_work_ms", "geometry_caller_cpu_ms"):
            if all(metric in step for step in trace):
                result[key][metric] = timings([step[metric] for step in trace], deadline_ms)
        for metric in ("geometry_skipped_workers", "geometry_idle_barrier_batches", "geometry_minor_faults",
                       "geometry_major_faults", "geometry_voluntary_switches", "geometry_involuntary_switches",
                       "main_thread_minor_faults", "main_thread_major_faults", "main_thread_voluntary_switches",
                       "main_thread_involuntary_switches", "geometry_caller_jobs"):
            if all(metric in step for step in trace): result[key][metric] = sum(step[metric] for step in trace)
        result[key]["slowest_cycles"] = [
            {k: v for k, v in step.items() if k.endswith(("_ms", "_faults", "_switches")) or k in ("cycle", "qp_ipm_calls")}
            for step in sorted(trace, key=lambda step: step["elapsed_ms"], reverse=True)[:5]]
    return {"path": str(path), "sha256": digest(path), "groups": result}


def pool_profiles(sealed, summaries, aliases, deadline_ms):
    groups = {}
    context_keys = ("query_dynamic_schedule", "query_chunk_size", "temporal_bounds", "rows_per_link",
                    "self_backend", "field_shift_m", "safe_distance_m", "early_accept", "compact_qp",
                    "feasibility_recovery", "clearance_validation", "bspline_row_capacity", "self_row_capacity",
                    "reuse_kinematics", "shared_shua", "query_thread_timing")
    for data, summary in zip(sealed, summaries):
        context = {key: data["request"].get(key) for key in context_keys}
        for run in data["result"]:
            variant = aliases.get(run["variant"], run["variant"])
            key = f'{run["workload"]}/N{run["horizon"]}/{variant}'
            group = groups.setdefault(key, {"configuration": run["configuration"], "query_context": context,
                                           "runs": [], "variants": set(), "sources": []})
            if group["configuration"] != run["configuration"] or group["query_context"] != context:
                raise SystemExit(f"cannot pool different effective configurations: {key}")
            group["runs"].append(run)
            group["variants"].add(run["variant"])
            source_key = f'{run["workload"]}/N{run["horizon"]}/{run["variant"]}'
            group["sources"].append(summary["groups"][source_key])
    result = {}
    for key, group in groups.items():
        for source, target in aliases.items():
            if source in group["variants"] and target not in group["variants"]:
                raise SystemExit(f"alias has no matching reference variant: {key}")
        runs = group["runs"]
        trace = [step for run in runs for step in run["run"]["trace"]]
        result[key] = {**timings([step["elapsed_ms"] for step in trace], deadline_ms),
                       "runs": len(runs), "variants": sorted(group["variants"]),
                       "configuration": group["configuration"], "query_context": group["query_context"],
                       "all_reached": all(run["run"]["reached"] for run in runs),
                       "original_geometry_min_h_m": min(run["run"]["min_original_1ms_h_m"] for run in runs),
                       "max_position_delta_rad": max(source["max_position_delta_rad"] for source in group["sources"]),
                       "constraint_refinements": sum(step["qp_constraint_refinements"] for step in trace),
                       "restorations": sum(step["feasibility_restorations"] for step in trace),
                       "mean_rows": statistics.mean(step["qp_row_slots"] for step in trace),
                       "mean_ipm_iterations": statistics.mean(step["qp_iterations"] for step in trace)}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profiles", nargs="+", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--baseline", default="reachable")
    parser.add_argument("--deadline-ms", type=float, default=16.,
                        help="strict elapsed-time target; equality counts as a miss")
    parser.add_argument("--pool", action="store_true", help="pool only identical effective configurations")
    parser.add_argument("--alias", action="append", default=[], metavar="SOURCE=TARGET",
                        help="pool a label with an existing variant after verifying equal configurations")
    parser.add_argument("--audits", nargs="*", type=Path, default=[])
    args = parser.parse_args()
    if not math.isfinite(args.deadline_ms) or args.deadline_ms <= 0:
        parser.error("deadline must be finite and positive")
    aliases = {}
    for alias in args.alias:
        if alias.count("=") != 1 or not all(alias.split("=")):
            parser.error("aliases must have the form SOURCE=TARGET")
        source, target = alias.split("=")
        if source == target or source in aliases:
            parser.error("alias sources must be distinct and differ from their target")
        aliases[source] = target
    if (aliases and not args.pool) or any(target in aliases for target in aliases.values()):
        parser.error("aliases require --pool and cannot form chains")
    identities = ("source_manifest_sha256", "sphere_model_sha256", "binding_validation_sha256",
                  "executable_sha256", "microi_mpc_library_sha256", "hpipm_library_sha256",
                  "blasfeo_library_sha256", "provider_source_sha256", "hpipm_source_sha256")
    sealed = [json.loads(path.read_text()) for path in args.profiles]
    audits = [(path, json.loads(path.read_text())) for path in args.audits]
    for data in sealed:
        for key in identities:
            if data[key] != sealed[0][key]:
                raise SystemExit(f"mixed build/model identities: {key}")
        files = {"executable_sha256": Path(data["native_directory"]) / "compare_bspline",
                 "microi_mpc_library_sha256": Path(data["product_prefix"]) / "lib/libmicroi_mpc.so"}
        for key, path in files.items():
            if digest(path) != data[key]:
                raise SystemExit(f"measured artifact has changed: {path}")
        for run in data["result"]:
            if not (run["variant"].startswith(("query_", "tail_", "latency_")) or
                    run["configuration"].get("reference_row_hint", False) or
                    run["configuration"].get("lqr_row_hint", False)):
                continue
            expected = dict(data["request"])
            expected.update({key: run["configuration"][key] for key in
                             ("fused_queries", "reuse_supports", "seeded_selection", "vector_supports", "pin_query_workers")})
            for key in ("query_workers", "query_task_completion", "query_caller_participates", "fixed_query_selection",
                        "reuse_self_rows", "self_cache_admission", "prefix_jacobians"):
                if key in run["configuration"]: expected[key] = run["configuration"][key]
            geometry_keys = ("query_workers", "query_chunk_size", "query_dynamic_schedule", "temporal_bounds",
                             "rows_per_link", "self_row_capacity", "field_shift_m", "safe_distance_m",
                             "reuse_kinematics", "reuse_self_rows", "self_backend", "clearance_validation",
                             "shared_shua", "fused_queries", "reuse_supports", "seeded_selection", "vector_supports",
                             "pin_query_workers", "query_thread_timing", "query_task_completion",
                             "query_caller_participates", "fixed_query_selection", "self_cache_admission", "prefix_jacobians")
            if not any(audit["result"]["passed"] and
                       all(audit[key] == data[key] for key in identities) and
                       all(audit["request"].get(key) == expected.get(key) for key in geometry_keys)
                       for _, audit in audits):
                raise SystemExit(f'missing matching current geometry audit for {run["variant"]}')
    report = {"scope": "offline closed-loop computeStep; original-geometry 1 ms audits outside timing; no robot transport",
              "tool_sha256": digest(Path(__file__)),
              "percentile": "sorted samples at floor(.99*(n-1)); no worst-case execution-time claim",
              "baseline_variant": args.baseline,
              "deadline_ms": args.deadline_ms,
              "geometry_audits": [{"path": str(path), "sha256": digest(path)} for path, _ in audits],
              "profiles": [summarize(path, args.baseline, args.deadline_ms) for path in args.profiles]}
    if args.pool:
        report["aliases"] = aliases
        report["pooled_groups"] = pool_profiles(sealed, report["profiles"], aliases, args.deadline_ms)
    report["validation_passed"] = all(
        group["all_reached"] and group["warmup_success"] and group["cycles_below_original_tolerance"] == 0 and
        group["online_full_scene_queries"] == 0 and group["online_self_queries"] == 0 and group["max_slack"] == 0
        for profile in report["profiles"] for group in profile["groups"].values())
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    for profile in report["profiles"]:
        print(profile["path"])
        for key, group in profile["groups"].items():
            if key.startswith("original_goal"):
                print(key, f'{group["mean_ms"]:.3f}/{group["p99_ms"]:.3f}/{group["max_ms"]:.3f} ms; '
                           f'>={args.deadline_ms:g} ms={group["at_or_above_deadline"]}/{group["samples"]}')
    if not report["validation_passed"]:
        raise SystemExit("closed-loop validation criteria failed; inspect the sealed reports")


if __name__ == "__main__":
    main()
