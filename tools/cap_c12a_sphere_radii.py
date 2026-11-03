#!/usr/bin/env python3
"""Shrink offline sphere radii to a source-convex outward cap, then validate.

An inside center has clearance d to its convex source boundary, so a radius at
most d+epsilon has an analytic outward bound epsilon. Coverage is checked again
after shrinking. Sphere centers, IDs and count are preserved.
"""

from __future__ import annotations

import argparse
import copy
import math
from pathlib import Path

import numpy as np
import trimesh

from audit_c12a_sphere_error import audit, convex_reference
from build_c12a_sphere_model import REPO, digest, read_json, transform, validate, write_json, write_model
from preview_c12a_sphere_model import preview


def cap_spheres(spheres: list[dict], pieces: dict, maximum: float, reserve: float) -> list[dict]:
    if not math.isfinite(maximum) or not math.isfinite(reserve) or not 0 < reserve < maximum:
        raise ValueError("require 0 < numerical reserve < maximum outward distance")
    result = copy.deepcopy(spheres)
    for sphere in result:
        planes = pieces[sphere["source_piece"]]["planes"]
        center = np.asarray(sphere["center_m"])
        clearance = -float(np.max(planes[:, :3] @ center + planes[:, 3]))
        if clearance <= 0 or sphere["radius_m"] <= 0:
            raise ValueError("requires positive radius and center inside source convex body")
        sphere["radius_before_cap_m"] = sphere["radius_m"]
        sphere["radius_m"] = min(sphere["radius_m"], clearance + maximum - reserve)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True,
                        help="uncapped model for the legacy radius-cap workflow")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--maximum", type=float, default=.010, help="outward cap, m")
    parser.add_argument("--reserve", type=float, default=1e-6, help="numerical reserve below cap, m")
    parser.add_argument("--spacing", type=float, default=.001)
    parser.add_argument("--link-spacing", action="append", default=["link1=.0005", "link3=.00075"])
    parser.add_argument("--max-lattice-points", type=int, default=80_000_000)
    args = parser.parse_args()
    source_hash = digest(args.model)
    model = read_json(args.model)
    if "radius_cap" in model:
        parser.error("rebuild the uncapped candidate and reduction before another cap experiment")
    spacings = {name: float(value) for name, value in (item.split("=", 1) for item in args.link_spacing)}
    if any(not math.isfinite(h) or h <= 0 for h in [args.spacing, *spacings.values()]):
        parser.error("coverage spacings must be finite and positive")
    if set(spacings) - {b["id"] for b in model["bodies"]}:
        parser.error("unknown link in coverage spacings")
    capped = copy.deepcopy(model)
    per_body = []
    all_bounds = []
    for body in capped["bodies"]:
        references = {}
        for piece in body["pieces"]:
            source = REPO / piece["path"]
            if digest(source) != piece["sha256"]:
                raise ValueError("stale source geometry")
            mesh = trimesh.load_mesh(source, process=True)
            references[piece["path"]] = convex_reference(transform(mesh.vertices, np.asarray(piece["T_body_mesh"])))
        body["spheres"] = cap_spheres(body["spheres"], references, args.maximum, args.reserve)
        changes = [s["radius_before_cap_m"] - s["radius_m"] for s in body["spheres"]]
        for ball in body["spheres"]:
            planes = references[ball["source_piece"]]["planes"]
            clearance = -float(np.max(planes[:, :3] @ np.asarray(ball["center_m"]) + planes[:, 3]))
            all_bounds.append({"sphere_id": ball["id"], "body": body["id"], "source_piece": ball["source_piece"],
                               "radius_m": ball["radius_m"], "center_boundary_clearance_m": clearance,
                               "outward_bound_m": max(0.0, ball["radius_m"] - clearance)})
        per_body.append({"body": body["id"], "changed_ball_count": sum(x > 0 for x in changes),
                         "maximum_radius_shrink_m": max(changes),
                         "coverage_spacing_m": spacings.get(body["id"], args.spacing)})
    capped["radius_cap"] = {"method": "shrink_only_by_source_convex_inside_clearance",
        "input_model_sha256": source_hash, "input_sphere_count": model["sphere_count"],
        "requested_max_outward_m": args.maximum, "numeric_reserve_m": args.reserve,
        "changed_ball_count": sum(b["changed_ball_count"] for b in per_body),
        "maximum_radius_shrink_m": max(b["maximum_radius_shrink_m"] for b in per_body),
        "centers_unchanged": True, "sphere_count_unchanged": True,
        "coverage_spacing_m": args.spacing, "coverage_spacing_by_body_m": spacings,
        "maximum_bounding_lattice_points_per_piece": args.max_lattice_points, "bodies": per_body}
    capped["coverage"]["basis"] = "per-link convex-piece volume lattices after outward radius cap"
    stage = REPO / "build-deps/c12a-spheres/radius-cap-check"
    write_model(capped, stage)
    print(f"Checking {model['sphere_count']} spheres after shrinking "
          f"{capped['radius_cap']['changed_ball_count']} radii", flush=True)
    checked = validate(stage / "model.json")
    write_json(stage / "validation.json", checked)
    errors = audit(stage / "model.json")
    if errors["maximum_link_outward_upper_m"] > args.maximum or \
            errors["maximum_link_inward_numerical_upper_m"] > 0:
        raise ValueError("capped candidate failed outward or inward distance validation")
    if digest(args.model) != source_hash:
        raise ValueError("input model changed during cap validation")
    frames_path = args.model.parent / "mora_frame_validation.json"
    frames = read_json(frames_path) if frames_path.exists() else None
    write_model(capped, args.output)
    new_hash = digest(args.output / "model.json")
    write_json(args.output / "validation.json", checked)
    write_json(args.output / "geometry_error.json", errors)
    write_json(args.output / "radius_cap.json", capped["radius_cap"])
    # The selection report describes the previous, unchanged candidate radii;
    # radius_cap records the subsequent shrink, so its scope stays explicit.
    if "reduction" in capped:
        write_json(args.output / "reduction.json", capped["reduction"])
    write_json(args.output / "outward_error.json", {
        "model_sha256": new_hash, "sphere_count": capped["sphere_count"],
        "method": "inside-center convex-source bound max(0, r - nearest supporting-plane clearance)",
        "reference": "URDF-declared convex-piece vertex hulls; per-sphere bound to its own source piece",
        "all_centers_inside_source_convex_hulls": True, "formal_interval_certificate": False,
        "maximum_outward_bound_m": max(row["outward_bound_m"] for row in all_bounds),
        "per_body_maximum_m": {b["id"]: max(r["outward_bound_m"] for r in all_bounds if r["body"] == b["id"])
                               for b in capped["bodies"]},
        "worst_sphere": max(all_bounds, key=lambda row: row["outward_bound_m"])})
    if frames and frames["model_sha256"] == source_hash:
        frames.update({"model_sha256": new_hash, "previous_model_sha256": source_hash,
                       "reused_after_radius_cap": True,
                       "reuse_reason": "URDF chain, link frames and sphere centers unchanged; radii shrunk"})
        write_json(args.output / "mora_frame_validation.json", frames)
    preview(args.output / "model.json", args.output / "preview.html")
    print(f"PASS: {capped['sphere_count']} spheres, outer upper "
          f"{errors['maximum_link_outward_upper_m'] * 1000:.6f} mm, "
          f"{checked['checked_lattice_points']:,} lattice points", flush=True)


if __name__ == "__main__":
    main()
