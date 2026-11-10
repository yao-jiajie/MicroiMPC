#!/usr/bin/env python3
"""Compare unfiltered MIR and executed MPC using original whole-arm geometry.

The counterfactual reference starts from each leg's actual committed q/v/a.
Its first robot/environment penetration is an obstruction witness. TCP line
intersection is not a criterion. Neither this audit nor its samples control MPC.
"""
from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import subprocess

from run_optimized_sequence import (REPO, TARGETS, OUTPUT, NATIVE, PRODUCT, HPIPM,
                                    read_json, write_json, sha, verify_segments,
                                    analytic_positions, ensure_native)


def minimum(rows, key):
    values = [row[key] for row in rows if row.get(key) is not None]
    return min(values) if values else None


def validate_directions(config, segments, legs):
    """Check endpoint sectors and whole-arm obstruction independently of TCP lines."""
    def obstructed(leg):
        witness = leg.get("unfiltered_reference_witness")
        return (leg["unfiltered_robot_environment_collision"] and witness is not None
                and witness["signed_distance_m"] < -1e-5)

    by_name = {s["name"]: s for s in segments}
    directions, inside_points = [], []
    for pair in config.get("ingress_pairs", []):
        outside = by_name[pair["outside"]]["world_tcp_m"]
        inside = by_name[pair["inside"]]["world_tcp_m"]
        x, y, z = outside
        side, direction = pair["sector"].split("_")
        side_ok = x < -.38 if side == "left" else x > -.07
        direction_ok = {"front": y < .85, "back": y >= 1.0,
                        "upper": z > .699, "lower": z <= .25}[direction]
        inside_ok = -.38 < inside[0] < -.07 and .73 < inside[1] < 1.22 and .02 < inside[2] < .623
        leg = next(p for p in legs if p["from_name"] == pair["outside"] and p["to_name"] == pair["inside"])
        if not (side_ok and direction_ok and inside_ok and obstructed(leg)):
            raise ValueError(f"direction/inside/whole-arm obstruction check failed: {pair['sector']}")
        directions.append({**pair, "outside_world_tcp_m": outside, "inside_world_tcp_m": inside,
                           "unfiltered_robot_environment_witness": leg["unfiltered_reference_witness"], "passed": True})
        inside_points.append(inside)
    if any(math.dist(a, b) < .03 for i, a in enumerate(inside_points) for b in inside_points[:i]):
        raise ValueError("inside TCP targets are repeated or separated by less than 30 mm")
    if config.get("require_unfiltered_robot_environment_collision", False) and any(
            not obstructed(p) for p in legs):
        raise ValueError("a consecutive leg has no original whole-arm environment penetration witness")
    return directions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--targets", type=Path, default=TARGETS)
    parser.add_argument("--output-dir", type=Path, default=OUTPUT)
    parser.add_argument("--native-dir", type=Path, default=NATIVE)
    parser.add_argument("--product-prefix", type=Path, default=PRODUCT)
    parser.add_argument("--hpipm-prefix", type=Path, default=HPIPM)
    args = parser.parse_args()
    config = read_json(args.targets)
    report_path = args.output_dir / "report.json"
    report = read_json(report_path)
    if sha(args.targets) != report["targets_sha256"]:
        raise ValueError("target file changed after the recorded run")
    result = report["result"]
    verify_segments(result)
    dense = analytic_positions(result)
    if [s["goal"] for s in result["segments"]] != [t["position"] for t in config["targets"]]:
        raise ValueError("recorded goals differ from the target file")
    asset = Path(report["request"]["manifest"]).parent
    if sha(asset / "manifest.json") != report["source_manifest_sha256"]:
        raise ValueError("field binding changed after the recorded run")
    from bind_environment_bspline import verify_binding
    manifest = verify_binding(asset)
    product, hpipm = args.product_prefix.resolve(), args.hpipm_prefix.resolve()
    ensure_native(args.native_dir, product, hpipm, True)
    native = args.native_dir / "run_target_sequence"
    targets = [{"name": segment["name"], "start": segment["initial_state"]["q"],
                "start_velocity": segment["initial_state"]["v"],
                "start_acceleration": segment["initial_state"]["a"], "position": segment["goal"]}
               for segment in result["segments"]]
    control_name = "__stationary_audit_control__"
    if any(t["name"] == control_name for t in targets):
        raise ValueError("target name reserved for the audit control")
    targets.append({"name": control_name, "start": result["segments"][0]["goal"],
                    "position": result["segments"][0]["goal"]})
    request = {**report["request"], "inspect_only": False, "screen_transitions": False,
               "audit_unfiltered_reference": True, "reference_audit_sample_period_s": .001, "targets": targets,
               "output_json": str((args.output_dir / "unfiltered_reference_audit.json").resolve())}
    request_path = args.output_dir / "unfiltered_reference_audit_request.json"
    write_json(request_path, request)
    environment = os.environ.copy()
    environment.update(OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
    environment["LD_LIBRARY_PATH"] = f"{product}/lib:{hpipm}/lib:" + environment.get("LD_LIBRARY_PATH", "")
    subprocess.run(["bash", str(REPO / "build-deps/run_microimpc.sh"), str(native), str(request_path)],
                   env=environment, cwd=REPO, check=True)
    audit_result = read_json(Path(request["output_json"]))
    if audit_result["sample_period_s"] != .001:
        raise ValueError("final reference audit requires 1 ms sampling")
    audited = audit_result["references"]
    control = audited.pop()
    if control["name"] != control_name or control["environment_collision"]:
        raise ValueError("stationary safe-pose audit control failed")
    if [r["name"] for r in audited] != [s["name"] for s in result["segments"]]:
        raise ValueError("incomplete unfiltered reference audit")
    legs = []
    for i, (segment, reference) in enumerate(zip(result["segments"], audited)):
        trace = result["trace"][segment["start_cycle"]:segment["end_cycle"]]
        legs.append({"from_name": "original_start" if i == 0 else result["segments"][i-1]["name"],
            "to_name": segment["name"], "initial_committed_state": segment["initial_state"],
            "unfiltered_robot_environment_collision": reference["environment_collision"],
            "unfiltered_reference_witness": reference["witness"],
            "reference_samples_until_witness_or_arrival": reference["samples_checked"],
            "minimum_executed_original_environment_1ms_h_m": minimum(trace, "min_original_environment_1ms_h_m"),
            "minimum_executed_original_self_1ms_h_m": minimum(trace, "min_original_self_1ms_h_m"),
            "arrived_and_settled": segment["reached"]})
    directions = validate_directions(config, result["segments"], legs)
    obstructed = sum(p["unfiltered_robot_environment_collision"] for p in legs)
    obstacle = {"scope": "offline original MORA whole-arm geometry; unfiltered direct MIR from each actual leg initial q/v/a, not a TCP chord or the rolling filtered trace",
        "targets_sha256": report["targets_sha256"], "scene_manifest_sha256": report["source_manifest_sha256"],
        "original_geometry_sha256": manifest["geometry_sha256"], "source_report_sha256": sha(report_path),
        "auditor_executable_sha256": sha(native), "auditor_script_sha256": sha(Path(__file__)),
        "reference_sample_period_s": .001, "penetration_witness_threshold_m": -1e-5,
        "witness_scope": "first penetration only, not maximum penetration along the full reference",
        "environment_safe_distance_m": manifest["safe_distance_m"], "self_safe_distance_m": .001,
        "whole_arm_obstructed_legs": obstructed, "all_targets_reached": result["all_reached"],
        "stationary_safe_pose_control": control,
        "directional_pairs": directions, "null_clearance_meaning": "no contact in configured activation band",
        "legs": legs}
    tcps = [s["world_tcp_m"] for s in result["segments"]]
    summary = {"scope": "one offline continuous MIR/MPC sequence; finite sampling, no timing or continuous-collision certificate",
        "targets_file": str(args.targets.resolve().relative_to(REPO)), "targets_sha256": report["targets_sha256"],
        "scene_manifest_sha256": report["source_manifest_sha256"], "source_report_sha256": sha(report_path),
        "native_build_inputs": report["native_build_inputs"], "native_executable_sha256": report["native_executable_sha256"],
        "product_library_sha256": report["product_library_sha256"], "horizon": result["horizon"],
        "control_period_s": result["control_period_s"], "all_reached": result["all_reached"],
        "cycle_count": result["cycles"], "motion_duration_s": result["cycles"] * result["control_period_s"],
        "samples_1ms": len(dense), "unique_targets": len(result["segments"]),
        "world_tcp_min_m": [min(p[j] for p in tcps) for j in range(3)],
        "world_tcp_max_m": [max(p[j] for p in tcps) for j in range(3)],
        "minimum_original_geometry_1ms_h_m": result["min_original_1ms_h_m"],
        "minimum_original_environment_1ms_h_m": minimum(result["trace"], "min_original_environment_1ms_h_m"),
        "maximum_compute_step_ms": result["max_cycle_ms"], "maximum_slack_m": max(t["max_slack"] for t in result["trace"]),
        "exact_committed_handover_states": True, "reference_strategy": "synchronous direct MIR; native HPIPM/SCP",
        "directional_pairs": directions, "whole_arm_obstructed_legs": obstructed,
        "targets": [{k: s[k] for k in ("name", "goal", "world_tcp_m", "start_cycle", "end_cycle")} for s in result["segments"]]}
    write_json(asset / "target_obstacle_validation.json", obstacle)
    write_json(asset / "scene_target_sequence_validation.json", summary)
    print(f"Audited {len(legs)} legs: {obstructed} whole-arm obstruction witnesses, {len(directions)} ingress pairs, {len(dense)} executed 1 ms samples")


if __name__ == "__main__":
    main()
