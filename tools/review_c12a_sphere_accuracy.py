#!/usr/bin/env python3
"""Review fixed-center sphere accuracy without changing the pinned asset.

Probe gaps are counterexamples to coverage, not estimates of its global maximum.
Radius caps are diagnostic candidates only. The goal audit uses the pinned static
environment and the retained sphere centers; no control or transport is run.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import trimesh

from audit_c12a_sphere_error import convex_reference
from build_c12a_sphere_model import REPO, digest, minimum_gap, read_json, transform, write_json
from build_environment_bspline import ASSET, EXTERNAL, endpoint_literals, external_module
from preview_c12a_sphere_model import link_poses


def body_probes(body: dict, rng: np.random.Generator) -> tuple[np.ndarray, dict]:
    probes, references = [], {}
    for piece in body["pieces"]:
        source = REPO / piece["path"]
        if digest(source) != piece["sha256"]:
            raise ValueError("source mesh hash mismatch")
        mesh = trimesh.load_mesh(source, process=True)
        vertices = transform(mesh.vertices, np.asarray(piece["T_body_mesh"]))
        reference = convex_reference(vertices)
        references[piece["path"]] = reference
        triangles = reference["surface"].triangles
        areas = np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                        triangles[:, 2] - triangles[:, 0]), axis=1) / 2
        selected = rng.choice(len(triangles), 10_000, p=areas / areas.sum())
        surface = np.einsum("ni,nij->nj", rng.dirichlet([1, 1, 1], len(selected)), triangles[selected])
        inside = vertices[rng.integers(len(vertices), size=(5_000, 4))]
        interior = np.einsum("ni,nij->nj", rng.dirichlet([1] * 4, len(inside)), inside)
        points = np.vstack([vertices, triangles.mean(axis=1), surface, interior])
        planes = reference["planes"]
        if np.max(points @ planes[:, :3].T + planes[:, 3]) > 1e-10:
            raise ValueError("a diagnostic point is outside its source convex hull")
        probes.append(points)
    return np.vstack(probes), references


def review_body(body: dict, seed: int) -> dict:
    points, references = body_probes(body, np.random.default_rng(seed))
    centers = np.asarray([s["center_m"] for s in body["spheres"]])
    radii = np.asarray([s["radius_m"] for s in body["spheres"]])
    face_distances = []
    for sphere in body["spheres"]:
        planes = references[sphere["source_piece"]]["planes"]
        face_distances.append(-np.max(planes[:, :3] @ sphere["center_m"] + planes[:, 3]))
    face_distances = np.asarray(face_distances)
    if np.any(face_distances <= 0):
        raise ValueError("the radius-cap formula requires inside sphere centers")

    # Every point attaining a positive gap is in an original convex solid.
    # Passing these probes is insufficient to establish full-volume coverage.
    caps = []
    for epsilon in [.010, .005, .002, .001, .0005]:
        capped = np.minimum(radii, face_distances + epsilon - 1e-6)
        gaps = minimum_gap(points, np.column_stack((centers, capped)))
        worst = int(np.argmax(gaps))
        caps.append({"outward_cap_m": epsilon, "numeric_reserve_m": 1e-6,
                     "shrunk_spheres": int(np.sum(capped < radii - 1e-12)),
                     "uncovered_probe_count_above_10nm": int(np.sum(gaps > 1e-8)),
                     "observed_inward_lower_bound_m": max(0., float(gaps[worst])),
                     "witness_in_link_m": points[worst].tolist()})
    raw = np.column_stack((centers, [s["raw_radius_m"] for s in body["spheres"]]))
    raw_gaps = minimum_gap(points, raw)
    required = minimum_gap(points, np.column_stack((centers, face_distances)))
    return {"body": body["id"], "sphere_count": len(radii), "probe_count": len(points),
            "source_convex_count": len(body["pieces"]),
            "fixed_center_per_source_cap_required_by_probes_m": float(np.max(required)),
            "fixed_center_bound_scope": "r_i <= source_face_distance_i + epsilon; "
                "necessary at these probes, not sufficient for full-volume coverage; "
                "a per-source cap can be conservative for a multi-piece link union",
            "retained_raw_radii_observed_inward_lower_bound_m": max(0., float(np.max(raw_gaps))),
            "caps": caps,
            "sphere_radius_diagnostics": [
                {"id": s["id"], "source_face_distance_m": float(d),
                 "outward_per_source_upper_m": max(0., s["radius_m"] - float(d)),
                 "added_radius_above_raw_m": s["radius_m"] - s["raw_radius_m"]}
                for s, d in zip(body["spheres"], face_distances)]}


def goal_review(model: dict, model_hash: str) -> dict:
    manifest = read_json(ASSET / "manifest.json")
    if manifest["sphere_model_sha256"] != model_hash:
        raise ValueError("sphere model does not match the pinned field experiment")
    cache = REPO / manifest["cache_directory"]
    geometry_path = cache / "geometry.json"
    if digest(geometry_path) != manifest["geometry_sha256"]:
        raise ValueError("static environment geometry hash mismatch")
    external_source = EXTERNAL / "methods/method_05_bspline/signed_field.py"
    if digest(external_source) != manifest["external_source_hashes"]["methods/method_05_bspline/signed_field.py"]:
        raise ValueError("external exact-query helper hash mismatch")
    module = external_module(EXTERNAL)
    parts, vertices, faces = module.geometry(geometry_path)
    _, goal = endpoint_literals()
    urdf = REPO / model["arm_urdf"]
    if digest(urdf) != model["arm_urdf_sha256"]:
        raise ValueError("robot URDF hash mismatch")
    frames = link_poses(urdf, goal)
    safe = .042
    rows = []
    for body in model["bodies"]:
        if body["id"] == "base_link":
            continue
        centers = transform([s["center_m"] for s in body["spheres"]], frames[body["id"]])
        exact = module.direct_signed(centers, parts, vertices, faces)
        h = exact - np.asarray([s["radius_m"] for s in body["spheres"]]) - safe
        raw_h = exact - np.asarray([s["raw_radius_m"] for s in body["spheres"]]) - safe
        order = np.argsort(h)
        rows.append({"body": body["id"], "minimum_h_m": float(np.min(h)),
                     "violating_sphere_count": int(np.sum(h < 0)),
                     "retained_raw_radii_minimum_h_m": float(np.min(raw_h)),
                     "nearest_spheres": [
                         {"id": body["spheres"][i]["id"], "h_m": float(h[i]),
                          "raw_radius_h_m": float(raw_h[i])} for i in order[:10]]})
    reference_path = ASSET / "goal_geometry_attribution_shift_0p1mm.json"
    reference = read_json(reference_path)
    if (reference["sphere_model_sha256"] != model_hash or reference["goal_q_rad"] != goal or
            reference["exact_environment_geometry_sha256"] != manifest["geometry_sha256"]):
        raise ValueError("stored original-robot goal reference has different inputs")
    minimum = min(r["minimum_h_m"] for r in rows)
    expected = reference["models"]["sphere_exact_environment"]["minimum_h_m"]
    if abs(minimum - expected) > 1e-9:
        raise ValueError("fresh goal query differs from the stored attribution")
    return {"q_rad": goal, "safe_distance_m": safe,
            "exact_sphere_minimum_h_m": minimum,
            "original_robot_reference": str(reference_path.relative_to(REPO)),
            "original_robot_reference_sha256": digest(reference_path),
            "original_robot_h_m_reused_from_reference": reference["original_robot_mora_minimum_h_m"],
            "violating_sphere_count": sum(r["violating_sphere_count"] for r in rows), "bodies": rows}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True,
                        help="historical model matching the pinned field experiment; the old asset has been removed")
    parser.add_argument("--output", type=Path, default=REPO / "build-deps/c12a-spheres/accuracy_review.json")
    parser.add_argument("--seed", type=int, default=20261031)
    args = parser.parse_args()
    model_path = args.model.resolve()
    model_hash = digest(model_path)
    model = read_json(model_path)
    rows = []
    for body in model["bodies"]:
        row = review_body(body, args.seed)
        rows.append(row)
        cap = next(c for c in row["caps"] if c["outward_cap_m"] == .001)
        print(f"{body['id']}: {row['probe_count']} probes; 1 mm radius cap leaves "
              f"an observed {cap['observed_inward_lower_bound_m'] * 1000:.6f} mm gap", flush=True)
    goal = goal_review(model, model_hash)
    if digest(model_path) != model_hash:
        raise ValueError("model changed during the review")
    write_json(args.output, {
        "format": "microi_mpc.offline_sphere_accuracy_review.v1", "length_unit": "m",
        "model_sha256": model_hash, "tool_sha256": digest(Path(__file__)), "seed": args.seed,
        "scope": "diagnostic radius caps and exact static-environment goal query; asset unchanged",
        "probe_method": "per convex: vertices, convex-hull face centroids, 10000 area-weighted "
            "surface points and 5000 interior convex combinations; no coverage lattice reused",
        "probe_count": sum(r["probe_count"] for r in rows),
        "formal_interval_certificate": False,
        "coverage_warning": "probe failure is a coverage counterexample; passing probes is not a "
            "full-volume coverage proof; shrunken and raw radii are not accepted runtime models",
        "bodies": rows, "goal": goal})
    print(f"Goal: {goal['violating_sphere_count']} spheres violate the 42 mm gap; report {args.output}")


if __name__ == "__main__":
    main()
