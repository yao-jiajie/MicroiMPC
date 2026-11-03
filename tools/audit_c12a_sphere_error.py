#!/usr/bin/env python3
"""Audit outward/inward deviations of each offline sphere-model link.

Outward bounds use the source convex bodies and explicit sphere witness points.
Inward bounds reuse a hash-matched full-lattice validation report; this command
does not repeat its 33-million-point enumeration. All evaluations use doubles,
not interval arithmetic. No online scene or control code is involved.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull
import trimesh

from build_c12a_sphere_model import REPO, digest, read_json, transform, write_json


def convex_reference(vertices: np.ndarray) -> dict:
    hull = ConvexHull(vertices)
    planes = hull.equations.copy()
    planes /= np.linalg.norm(planes[:, :3], axis=1)[:, None]
    return {"planes": planes,
            "surface": trimesh.Trimesh(vertices=vertices, faces=hull.simplices, process=False)}


def distance_to_union(point: np.ndarray, pieces: dict) -> tuple[float, np.ndarray]:
    closest = None
    distance = math.inf
    for piece in pieces.values():
        planes = piece["planes"]
        if np.max(planes[:, :3] @ point + planes[:, 3]) <= 0:
            return 0.0, point.copy()
        points, distances, _ = trimesh.proximity.closest_point_naive(piece["surface"], point[None, :])
        if distances[0] < distance:
            distance = float(distances[0])
            closest = points[0]
    return distance, closest


def outward_error(spheres: list[dict], pieces: dict) -> dict:
    candidates = []
    for sphere in spheres:
        center = np.asarray(sphere["center_m"])
        planes = pieces[sphere["source_piece"]]["planes"]
        signed = planes[:, :3] @ center + planes[:, 3]
        face = int(np.argmax(signed))
        if signed[face] >= 0:
            raise ValueError("inside-center bound requires a center strictly inside its source hull")
        bound = max(0.0, sphere["radius_m"] + float(signed[face]))
        point = center + sphere["radius_m"] * planes[face, :3]
        candidates.append((bound, sphere["id"], point))
    candidates.sort(key=lambda row: (-row[0], row[1]))
    upper = candidates[0][0]
    lower = -math.inf
    witness = None
    for bound, sphere_id, point in candidates:
        if bound < lower - 1e-12:
            break
        distance, nearest = distance_to_union(point, pieces)
        if distance > lower:
            lower = distance
            witness = {"sphere_id": sphere_id, "point_in_link_m": point.tolist(),
                       "closest_reference_point_in_link_m": nearest.tolist()}
        if upper - lower <= 1e-10:
            break
    if lower > upper + 1e-10:
        raise ValueError("witness distance exceeds the analytic bound")
    return {"outward_witness_distance_m": lower, "outward_analytic_upper_m": upper,
            "witness_bound_difference_m": upper - lower,
            "numerically_tight_within_1e_10_m": abs(upper - lower) <= 1e-10,
            "witness": witness}


def inward_error(reports: list[dict], spacing: float) -> dict:
    upper = max(p["maximum_exported_grid_gap_m"] + math.sqrt(3) * p.get("coverage_spacing_m", spacing) / 2
                for p in reports)
    return {"inward_upper_from_lattice_m": max(0.0, upper),
            "remaining_lattice_cover_margin_m": -upper,
            "checked_lattice_points": sum(p["checked_lattice_points"] for p in reports),
            "independent_probe_count": sum(p["independent_probe_count"] for p in reports),
            "maximum_probe_uncovered_m": max(0.0, max(p["maximum_exported_probe_gap_m"] for p in reports))}


def audit(model_path: Path) -> dict:
    model = read_json(model_path)
    if "precision_cover" in model:
        from build_c12a_sphere_precision import audit_precision
        return audit_precision(model_path)
    model_hash = digest(model_path)
    validation_path = model_path.parent / "validation.json"
    validation = read_json(validation_path)
    if not validation["passed"] or validation["model_sha256"] != model_hash:
        raise ValueError("run the full model validator before auditing a changed model")
    rows = []
    for body in model["bodies"]:
        references = {}
        for piece in body["pieces"]:
            source = REPO / piece["path"]
            if digest(source) != piece["sha256"]:
                raise ValueError("source mesh hash mismatch")
            mesh = trimesh.load_mesh(source, process=True)
            vertices = transform(mesh.vertices, np.asarray(piece["T_body_mesh"]))
            references[piece["path"]] = convex_reference(vertices)
        row = {"body": body["id"], "sphere_count": len(body["spheres"]),
               **outward_error(body["spheres"], references),
               **inward_error([p for p in validation["pieces"] if p["body"] == body["id"]],
                              validation["coverage_spacing_m"])}
        rows.append(row)
        print(f"{body['id']}: outward witness {row['outward_witness_distance_m'] * 1000:.6f} mm; "
              f"upper {row['outward_analytic_upper_m'] * 1000:.6f} mm; "
              f"inward numerical upper {row['inward_upper_from_lattice_m'] * 1000:.6f} mm")
    if digest(model_path) != model_hash:
        raise ValueError("model changed during audit")
    return {"model_sha256": model_hash, "sphere_count": model["sphere_count"],
            "reference": "each named link's union of URDF-declared convex-piece vertex hulls",
            "length_unit": "m", "formal_interval_certificate": False,
            "inward_evidence": "reused full-volume lattice coverage check evaluated in double precision",
            "validation_report_sha256": digest(validation_path),
            "maximum_link_outward_witness_m": max(r["outward_witness_distance_m"] for r in rows),
            "maximum_link_outward_upper_m": max(r["outward_analytic_upper_m"] for r in rows),
            "maximum_link_inward_numerical_upper_m": max(r["inward_upper_from_lattice_m"] for r in rows),
            "bodies": rows}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=REPO / "assets/sphere_models/c12a_10mm/model.json")
    args = parser.parse_args()
    result = audit(args.model)
    write_json(args.model.parent / "geometry_error.json", result)
