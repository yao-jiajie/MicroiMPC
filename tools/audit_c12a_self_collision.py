#!/usr/bin/env python3
"""Audit the current offline sphere pairs with SHUA and exact enumeration."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess

from bind_environment_bspline import BOUND_ASSET, verify_binding
from build_c12a_sphere_model import REPO, read_json, write_json
from build_environment_bspline import NATIVE, sha


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--asset-dir", type=Path, default=BOUND_ASSET)
    parser.add_argument("--repeats", type=int, default=3)
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("positive repeat count required")
    asset = args.asset_dir.resolve()
    manifest = verify_binding(asset)
    directory = REPO/manifest["query_cache_directory"]/"self"
    directory.mkdir(parents=True, exist_ok=True)
    paths = []
    for repeat in range(args.repeats):
        path = directory/f"run_{repeat+1}.json"
        paths.append(path)
        with (directory/f"run_{repeat+1}.log").open("w") as log:
            subprocess.run(["bash", str(REPO/"build-deps/run_microimpc.sh"), str(NATIVE/"shua_self_probe"),
                str(path), str(asset/"manifest.json")], cwd=REPO, stdout=log, stderr=subprocess.STDOUT, check=True)
    reports = [read_json(path) for path in paths]
    reference = reports[0]
    keys = ("state_index", "shua_distance_m", "double_enumeration_m", "shua_witness_a", "shua_witness_b",
            "body_a", "body_b", "contacts_within_20mm", "contact_body_pairs")
    def geometry(report):
        return [{key: row[key] for key in keys} for row in report["cases"]]
    if any(geometry(report) != geometry(reference) for report in reports):
        raise ValueError("repeated self-query geometry differs")
    summary = {"passed": all(r["poses_below_1mm_self_clearance"] == 0 for r in reports),
        "scope": reference["scope"], "online_self_backend": "MORA convex geometry; SHUA is an offline audit only",
        "source_manifest_sha256": sha(asset/"manifest.json"), "sphere_model_sha256": manifest["sphere_model_sha256"],
        "q_states_sha256": manifest["q_states_sha256"],
        "source_sha256": sha(REPO/"tools/environment_bspline/shua_self_probe.cpp"),
        "binary_sha256": sha(NATIVE/"shua_self_probe"), "driver_sha256": sha(Path(__file__)),
        "sphere_count": reference["sphere_count"], "enabled_body_pair_count": reference["enabled_body_pair_count"],
        "pose_count": len(reference["cases"]), "queries_per_mode_per_repeat": len(reference["cases"])*100,
        "repeats": args.repeats, "comparison_scope": reference["timing_comparability"],
        "start": reference["cases"][0], "goal": reference["cases"][-1],
        "minimum_sphere_clearance_case": min(reference["cases"], key=lambda row: row["shua_distance_m"]),
        "poses_below_1mm_self_clearance": reference["poses_below_1mm_self_clearance"],
        "fp32_against_double_enumeration_max_error_m": max(r["fp32_against_double_enumeration_max_error_m"] for r in reports),
        "contacts_count_verified_by_exhaustive_enumeration": True,
        "timing_mean_us": {key: sum(r[key]["mean_us"] for r in reports)/len(reports)
                           for key in ("shua_timing", "shua_20mm_contacts_timing", "mora_cbf_timing")},
        "input_reports_sha256": {str(path.relative_to(REPO)): sha(path) for path in paths},
        "cases": reference["cases"], "mora_pair_rules": reference["mora_pair_rules"]}
    write_json(asset/"self_collision_validation.json", summary)
    write_json((REPO/manifest["sphere_model"]).parent/"self_collision_validation.json", summary)
    print(json.dumps({k:v for k,v in summary.items() if k not in ("cases", "mora_pair_rules", "input_reports_sha256")}, indent=2))
    if not summary["passed"]:
        raise ValueError("sphere self clearance is below the declared 1 mm threshold")


if __name__ == "__main__":
    main()
