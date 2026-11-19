#!/usr/bin/env python3
"""Re-run external ASD, enforce a continuous convex-source outward budget,
and check full-volume coverage by adaptive boxes before exporting an asset.

This is offline asset preparation. ASD supplies all sphere centers. The radius
policy and coverage checks use doubles, not interval arithmetic. Existing assets
and runtime field manifests are not rewritten by the default output path.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import copy
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import resource
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

if __name__ == "__main__":
    # Tiny repeated halfspace products should not start a machine-wide BLAS
    # team. Native ASD processes have their own explicit worker/thread limits.
    for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ.setdefault(variable, "1")

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.distance import cdist
import trimesh

from audit_c12a_sphere_error import convex_reference, distance_to_union
from build_c12a_sphere_model import (ASD_DEFAULT, REPO, SCENE_DEFAULT, digest, inventory,
                                     minimum_gap, read_json, transform, write_json, write_model)
from preview_c12a_sphere_model import PARK, link_poses, preview
from reduce_c12a_sphere_model import select_spheres

GUARD = 1e-8


class UncoveredBox(ValueError):
    """A box whose coverage remains unresolved; never a passing certificate."""

    def __init__(self, lower, upper):
        self.lower, self.upper = lower.copy(), upper.copy()
        super().__init__(f"unresolved volume-cover box: lower={lower.tolist()}, upper={upper.tolist()}")


def source_clearance(centers: np.ndarray, reference: dict) -> np.ndarray:
    """Positive inside distance to boundary; negative exact outside distance."""
    planes = reference["planes"]
    clearance = -np.max(centers @ planes[:, :3].T + planes[:, 3], axis=1)
    outside = clearance < 0
    if np.any(outside):
        _, distance, _ = trimesh.proximity.closest_point_naive(reference["surface"], centers[outside])
        clearance[outside] = -distance
    return clearance


def ball_indices(balls: np.ndarray) -> list[tuple[np.ndarray, cKDTree, float]]:
    """Group radius scales to avoid scanning distant small balls for each box."""
    bands = np.floor(np.log2(balls[:, 3])).astype(int)
    groups = []
    for band in np.unique(bands):
        ids = np.flatnonzero(bands == band)
        groups.append((ids, cKDTree(balls[ids, :3]), float(np.max(balls[ids, 3])) + GUARD))
    return groups


def box_cover_pairs(center: np.ndarray, half: np.ndarray, balls: np.ndarray,
                    groups: list) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return all ball/box pairs that cover the entire closed box with reserve.

    A covering ball contains the box center. Each radius group's spatial query
    therefore retains every possible coverer, before the farthest-corner check.
    """
    rows, columns, residuals = [], [], []
    for ids, tree, radius in groups:
        neighbors = tree.query_ball_point(center, radius)
        count = np.asarray([len(n) for n in neighbors])
        if not np.any(count):
            continue
        row = np.repeat(np.arange(len(center)), count)
        col = ids[np.concatenate([np.asarray(n, dtype=int) for n in neighbors])]
        farthest = np.abs(center[row] - balls[col, :3]) + half[row]
        residual = np.linalg.norm(farthest, axis=1) - balls[col, 3]
        keep = residual <= -GUARD
        rows.append(row[keep])
        columns.append(col[keep])
        residuals.append(residual[keep])
    if not rows:
        return np.empty(0, dtype=int), np.empty(0, dtype=int), np.empty(0)
    return np.concatenate(rows), np.concatenate(columns), np.concatenate(residuals)


def adaptive_cover(vertices: np.ndarray, reference: dict, balls: np.ndarray, *,
                   minimum_extent: float = .000025, maximum_boxes: int = 2_000_000,
                   signatures: bool = False, repair_candidates: np.ndarray | None = None,
                   repair_extent: float = .0005, witnesses: list | None = None,
                   maximum_witnesses: int = 1024, witness_margin: float = .00005) -> tuple[dict, set[int]]:
    """Partition the source AABB; each retained box must fit inside one ball.

    A separating convex supporting plane excludes a box. Otherwise it is either
    wholly covered by a ball or bisected along its longest axis. Unresolved small
    boxes and exhausted budgets fail. Repair mode instead collects failed
    constraints and reports passed=false; it never accepts an unresolved cover.
    Accepted boxes cover the source interior,
    including possible cavities of the sphere union, without a surface-only test.
    """
    if (balls.ndim != 2 or balls.shape[1] != 4 or not len(balls) or
            not np.isfinite(balls).all() or np.any(balls[:, 3] <= GUARD) or
            not math.isfinite(minimum_extent) or minimum_extent <= 0 or maximum_boxes < 1 or
            maximum_witnesses < 1):
        raise ValueError("invalid adaptive-cover parameters")
    planes = reference["planes"].copy()
    planes[:, 3] -= np.maximum(0, np.max(vertices @ planes[:, :3].T + planes[:, 3], axis=0)) + GUARD
    pending = [(vertices.min(axis=0), vertices.max(axis=0))]
    groups = ball_indices(balls)
    repair_groups = ball_indices(repair_candidates) if repair_candidates is not None else None
    masks: set[int] = set()
    visited = excluded = accepted = unresolved = 0
    worst_residual = -math.inf
    truncated = False
    begin = time.perf_counter()
    while pending:
        batch, pending = pending[-128:], pending[:-128]
        lower = np.asarray([b[0] for b in batch])
        upper = np.asarray([b[1] for b in batch])
        center, half = (lower + upper) / 2, (upper - lower) / 2
        visited += len(batch)
        if visited > maximum_boxes:
            raise ValueError("adaptive volume-cover box budget exhausted")
        outside = np.any(center @ planes[:, :3].T - half @ np.abs(planes[:, :3]).T + planes[:, 3] > 0,
                         axis=1)
        excluded += int(np.sum(outside))
        lower, upper, center, half = (x[~outside] for x in (lower, upper, center, half))
        # A ball is convex; the farthest box corner is obtained independently
        # in each coordinate. Shrinking by GUARD reserves arithmetic tolerance.
        row, col, residual = box_cover_pairs(center, half, balls, groups)
        covered = np.zeros(len(center), dtype=bool)
        covered[row] = True
        accepted += int(np.sum(covered))
        if np.any(covered):
            best_residual = np.full(len(center), np.inf)
            np.minimum.at(best_residual, row, residual)
            worst_residual = max(worst_residual, float(np.max(best_residual[covered])))
        if signatures and np.any(covered):
            covers = np.zeros((len(center), len(balls)), dtype=bool)
            covers[row, col] = True
            packed = np.packbits(covers[covered], axis=1, bitorder="little")
            masks.update(int.from_bytes(row.tobytes(), "little") for row in packed)
        repair_masks = {}
        point_repairs = {}
        if witnesses is not None:
            eligible = np.flatnonzero(~covered & (np.max(upper - lower, axis=1) <= .001))
            points = center[eligible].copy()
            outside_source = np.any(points @ reference["planes"][:, :3].T + reference["planes"][:, 3] > 0,
                                    axis=1)
            if np.any(outside_source):
                closest, _, _ = trimesh.proximity.closest_point_naive(reference["surface"], points[outside_source])
                points[outside_source] = closest
            gap = minimum_gap(points, balls)
            point_repairs = {int(i): p for i, p, g in zip(eligible, points, gap) if g > -witness_margin}
        if repair_candidates is not None:
            eligible = np.flatnonzero(~covered & (np.max(upper - lower, axis=1) <= max(repair_extent, minimum_extent)))
            rr, rc, _ = box_cover_pairs(center[eligible], half[eligible], repair_candidates, repair_groups)
            repairs = np.zeros((len(eligible), len(repair_candidates)), dtype=bool)
            repairs[rr, rc] = True
            for index, repair in zip(eligible, repairs):
                if np.any(repair):
                    repair_masks[index] = int.from_bytes(np.packbits(repair, bitorder="little").tobytes(), "little")
        for index in np.flatnonzero(~covered):
            lo, hi = lower[index], upper[index]
            axis = int(np.argmax(hi - lo))
            if index in point_repairs:
                witnesses.append(point_repairs[index])
                unresolved += 1
                if len(witnesses) >= maximum_witnesses:
                    truncated = True
                    pending.clear()
                    break
                continue
            if index in repair_masks:
                masks.add(repair_masks[index])
                unresolved += 1
                continue
            if hi[axis] - lo[axis] <= minimum_extent:
                if witnesses is not None:
                    witnesses.append((lo + hi) / 2)
                    unresolved += 1
                    if len(witnesses) >= maximum_witnesses:
                        truncated = True
                        pending.clear()
                        break
                    continue
                raise UncoveredBox(lo, hi)
            middle = (lo[axis] + hi[axis]) / 2
            left_hi, right_lo = hi.copy(), lo.copy()
            left_hi[axis] = right_lo[axis] = middle
            pending.extend([(lo, left_hi), (right_lo, hi)])
    return {"method": "adaptive_convex_box_cover", "passed": unresolved == 0, "visited_boxes": visited,
            "plane_excluded_boxes": excluded, "covered_boxes": accepted, "unresolved_boxes": unresolved,
            "minimum_extent_m": minimum_extent, "maximum_boxes": maximum_boxes,
            "arithmetic_reserve_m": GUARD, "maximum_accepted_box_residual_m": worst_residual,
            "inward_numerical_upper_m": 0. if unresolved == 0 else None,
            "witness_search_truncated": truncated, "formal_interval_certificate": False,
            "seconds": time.perf_counter() - begin}, masks


def references_for(body: dict) -> dict:
    references = {}
    for piece in body["pieces"]:
        source = REPO / piece["path"]
        if digest(source) != piece["sha256"]:
            raise ValueError("source mesh hash mismatch")
        mesh = trimesh.load_mesh(source, process=True)
        vertices = transform(mesh.vertices, np.asarray(piece["T_body_mesh"]))
        references[piece["path"]] = {**convex_reference(vertices), "vertices": vertices}
    return references


def independent_probes(reference: dict, *, seed: int = 20261031) -> np.ndarray:
    rng = np.random.default_rng(seed)
    triangles = reference["surface"].triangles
    area = np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                   triangles[:, 2] - triangles[:, 0]), axis=1) / 2
    selected = rng.choice(len(triangles), 10_000, p=area / area.sum())
    surface = np.einsum("ni,nij->nj", rng.dirichlet([1, 1, 1], len(selected)), triangles[selected])
    vertices = reference["vertices"]
    interior = vertices[rng.integers(len(vertices), size=(5_000, 4))]
    inside = np.einsum("ni,nij->nj", rng.dirichlet([1] * 4, len(interior)), interior)
    return np.vstack([vertices, triangles.mean(axis=1), surface, inside])


def check_body(body: dict, settings: dict, *, signatures: bool = False) -> tuple[list[dict], set[int]]:
    references = references_for(body)
    balls = np.asarray([[*s["center_m"], s["radius_m"]] for s in body["spheres"]])
    reports, masks = [], set()
    for piece in body["pieces"]:
        ref = references[piece["path"]]
        probes = independent_probes(ref)
        gap = minimum_gap(probes, balls)
        if np.max(gap) > 0:
            raise ValueError(f"uncovered source probe in {body['id']}: gap={np.max(gap)} m; "
                             f"point={probes[np.argmax(gap)].tolist()}")
        report, local = adaptive_cover(ref["vertices"], ref, balls, signatures=signatures,
                                      minimum_extent=settings["minimum_extent_m"],
                                      maximum_boxes=settings["maximum_boxes_per_piece"])
        report.update({"body": body["id"], "source": piece["path"],
                       "independent_probe_count": len(probes),
                       "maximum_exported_probe_gap_m": float(np.max(gap)),
                       "covering_sphere_count": len(balls)})
        reports.append(report)
        masks.update(local)
    return reports, masks


def reduce_precision_body(body: dict, settings: dict) -> tuple[dict, dict]:
    """Select a subset, adding whole-box constraints when its volume check fails.

    Probe constraints propose a small subset; they never accept it. A successful
    complete box check is mandatory. New interior witnesses or unresolved boxes
    add constraints in batches. The original full-cover box constraints
    provide a checked fallback if the bounded constraint-generation loop ends.
    """
    _, full_masks = check_body(body, settings, signatures=True)
    original = body["spheres"]
    balls = np.asarray([[*s["center_m"], s["radius_m"]] for s in original])
    masks: set[int] = set()
    for ref in references_for(body).values():
        points = independent_probes(ref)
        for first in range(0, len(points), 512):
            distance = cdist(points[first:first + 512], balls[:, :3])
            best_margin = np.max(balls[None, :, 3] - distance, axis=1)
            reserve = np.minimum(.00025, best_margin / 2)
            covers = distance <= balls[None, :, 3] - np.maximum(GUARD, reserve)[:, None]
            masks.update(int.from_bytes(row.tobytes(), "little")
                         for row in np.packbits(covers, axis=1, bitorder="little"))
    if 0 in masks:
        raise ValueError("full candidates lack probe coverage reserve")
    added = 0
    fallback = False
    refs = references_for(body)
    for iteration in range(9):
        if iteration == 8:
            masks.update(full_masks)
            fallback = True
        print(f"Subset {body['id']} round {iteration + 1}: {len(masks)} constraints", flush=True)
        selected, report = select_spheres(masks, len(original), 5)
        print(f"Subset {body['id']}: {len(selected)} spheres; checking volume", flush=True)
        candidate = copy.deepcopy(body)
        candidate["spheres"] = [original[i] for i in selected]
        repairs: set[int] = set()
        subset = balls[selected]
        try:
            for ref in refs.values():
                _, missing = adaptive_cover(ref["vertices"], ref, subset,
                                            minimum_extent=settings["minimum_extent_m"],
                                            maximum_boxes=settings["maximum_boxes_per_piece"], repair_candidates=balls)
                repairs.update(missing)
        except ValueError as error:
            if str(error) != "adaptive volume-cover box budget exhausted" or fallback:
                raise
            masks.update(full_masks)
            fallback = True
            continue
        if not repairs:
            checked, _ = check_body(candidate, settings)
            report.update({"constraint_generation_rounds": iteration + 1,
                           "added_witness_or_box_constraints": added,
                           "used_full_cover_box_fallback": fallback,
                           "verified_volume_boxes": sum(r["visited_boxes"] for r in checked)})
            report["fixed_constraint_subset_optimal"] = report.pop("fixed_candidate_grid_optimal")
            return candidate, report
        fresh = repairs - masks
        if not fresh or iteration == 8:
            raise ValueError("volume-cover constraint generation failed to make progress")
        masks.update(fresh)
        added += len(fresh)
    raise AssertionError("bounded constraint generation did not return")


def validate_grid_center(sphere: dict, piece: dict) -> None:
    """Replay the exported ASD grid coordinate in the declared link frame."""
    if "asd_candidate_grid" not in piece:
        return
    grid = piece["asd_candidate_grid"]
    index = np.asarray(sphere["asd_center_index"])
    stride = sphere["asd_grid_stride"]
    if (index.shape != (3,) or index.dtype.kind not in "iu" or np.any(index < 0) or
            stride not in (1, grid["stride"]) or grid["stride"] < 1):
        raise ValueError("invalid ASD candidate lattice coordinate")
    spacing = grid["candidate_spacing_m"] / grid["stride"] * stride
    local = np.asarray(grid["grid_origin_m"]) + index * spacing
    expected = transform(local, np.asarray(piece["T_body_mesh"]))
    if np.max(np.abs(expected - sphere["center_m"])) > 1e-12:
        raise ValueError("sphere center differs from its ASD source grid")


def body_outward_budget(settings: dict, body_id: str) -> float:
    """Return the link's declared outward cap, bounded by the global cap."""
    maximum = settings["maximum_outward_m"]
    value = settings.get("maximum_outward_by_body_m", {}).get(body_id, maximum)
    if not math.isfinite(value) or not settings["numeric_reserve_m"] < value <= maximum:
        raise ValueError(f"invalid outward budget for {body_id}")
    return value


def validate_precision(model_path: Path) -> dict:
    model_hash = digest(model_path)
    model = read_json(model_path)
    settings = model["precision_cover"]
    if (settings["method"] != "source_convex_outward_budget_then_adaptive_cover" or
            not all(math.isfinite(settings[k]) for k in
                    ("maximum_outward_m", "numeric_reserve_m", "minimum_extent_m")) or
            not 0 < settings["numeric_reserve_m"] < settings["maximum_outward_m"] or
            settings["minimum_extent_m"] <= 0 or settings["maximum_boxes_per_piece"] < 1):
        raise ValueError("invalid precision-cover policy")
    expected, urdf, scene = inventory(REPO / Path(model["scene"]["scene"]).parent)
    budgets = settings.get("maximum_outward_by_body_m", {})
    if not isinstance(budgets, dict) or set(budgets) - {b["id"] for b in expected}:
        raise ValueError("unknown link in outward budgets")
    for original in expected:
        body_outward_budget(settings, original["id"])
    if (model["format"] != "microi_mpc.offline_sphere_model.v1" or
            model["units"] != {"length": "m", "joint": "rad"} or scene != model["scene"] or
            digest(urdf) != model["arm_urdf_sha256"] or
            [b["id"] for b in model["bodies"]] != [b["id"] for b in expected]):
        raise ValueError("model identity, scene or URDF mismatch")
    all_spheres = [s for b in model["bodies"] for s in b["spheres"]]
    if (len(all_spheres) != model["sphere_count"] or
            [s["id"] for s in all_spheres] != list(range(len(all_spheres)))):
        raise ValueError("sphere count or stable IDs mismatch")
    source_xml = ET.parse(urdf).getroot()
    exported = ET.parse(model_path.parent / model.get("sphere_urdf", "c12a_spheres.urdf")).getroot()
    if source_xml.get("name") != model["robot"] or exported.get("name") != model["robot"] + "_offline_spheres":
        raise ValueError("sphere asset robot identity differs from source URDF")
    def structure(element):
        return element.tag, element.attrib, [structure(child) for child in element]
    if [structure(j) for j in source_xml.findall("joint")] != [structure(j) for j in exported.findall("joint")]:
        raise ValueError("export changed the source joint chain")
    with (model_path.parent / "spheres.csv").open() as stream:
        csv_rows = list(csv.DictReader(stream))
    if len(csv_rows) != len(all_spheres):
        raise ValueError("CSV sphere count mismatch")
    reports = []
    ball_outward_checks = []
    upper = 0.
    for body, original in zip(model["bodies"], expected):
        outward_cap = body_outward_budget(settings, body["id"])
        union_policy = body.get("radius_policy") == "per_link_convex_union"
        if body.get("radius_policy") not in (None, "per_link_convex_union") or (union_policy and model["robot"] != "Agilebot_GBT_C12B"):
            raise ValueError("unsupported link radius policy")
        if union_policy:
            from c12b_union_outward import ball_outward_upper
        if ([{k: p[k] for k in ("path", "sha256", "T_body_mesh")} for p in body["pieces"]] !=
                original["pieces"]):
            raise ValueError("source piece inventory mismatch")
        refs = references_for(body)
        for piece in body["pieces"]:
            selected = [s["source_ball_index"] for s in body["spheres"] if s["source_piece"] == piece["path"]]
            if len(selected) != len(set(selected)) or any(i < 0 or i >= piece["asd_ball_count"] for i in selected):
                raise ValueError("invalid retained ASD source indices")
        collisions = exported.find(f"link[@name='{body['id']}']").findall("collision")
        if len(collisions) != len(body["spheres"]):
            raise ValueError("URDF sphere count mismatch")
        for sphere, collision in zip(body["spheres"], collisions):
            values = np.asarray([*sphere["center_m"], sphere["radius_m"], sphere["raw_radius_m"]])
            if not np.isfinite(values).all() or np.any(values[3:] <= 0):
                raise ValueError("invalid sphere center/radius")
            row = csv_rows[sphere["id"]]
            csv_values = [float(row[k]) for k in ("center_x_m", "center_y_m", "center_z_m",
                                                  "radius_m", "raw_radius_m")]
            if (int(row["id"]) != sphere["id"] or row["body"] != body["id"] or
                    csv_values != values.tolist() or
                    [float(x) for x in collision.find("origin").get("xyz").split()] != sphere["center_m"] or
                    float(collision.find("geometry/sphere").get("radius")) != sphere["radius_m"]):
                raise ValueError("JSON/CSV/URDF disagreement")
            ref = refs[sphere["source_piece"]]
            source_piece = next(p for p in body["pieces"] if p["path"] == sphere["source_piece"])
            validate_grid_center(sphere, source_piece)
            depth = float(source_clearance(values[None, :3], ref)[0])
            if union_policy:
                check = ball_outward_upper(values[:3], sphere["radius_m"], refs, outward_cap)
                if not check["passed"]:
                    raise ValueError(f"whole-ball outward bound failed for {body['id']} sphere {sphere['id']}")
                ball_outward_checks.append({"body": body["id"], "sphere_id": sphere["id"], **check})
                outward = check["upper_m"]
            else:
                expected_radius = depth + outward_cap - settings["numeric_reserve_m"]
                if abs(sphere["radius_m"] - expected_radius) > 1e-12:
                    raise ValueError("sphere radius violates the convex-source outward policy")
                outward = sphere["radius_m"] - depth
            if outward > outward_cap:
                raise ValueError(f"sphere exceeds outward budget for {body['id']}")
            upper = max(upper, outward)
        checked, _ = check_body(body, settings)
        reports.extend(checked)
    frame_error = 0.
    for q in ([0.] * 6, PARK, [.3, -.4, .8, -.2, .6, .5], [-1., .7, -1.2, .6, -.3, 1.]):
        first, second = link_poses(urdf, q), link_poses(model_path.parent / model.get("sphere_urdf", "c12a_spheres.urdf"), q)
        if set(first) != set(second):
            raise ValueError("exported link inventory mismatch")
        frame_error = max(frame_error, max(float(np.max(np.abs(first[k] - second[k]))) for k in first))
    if frame_error > 1e-13 or upper > settings["maximum_outward_m"] or digest(model_path) != model_hash:
        raise ValueError("FK, outward cap or model stability check failed")
    return {"passed": True, "model_sha256": model_hash, "sphere_count": model["sphere_count"],
            "method": "adaptive_convex_box_cover", "pieces": reports,
            "visited_boxes": sum(r["visited_boxes"] for r in reports),
            "independent_probe_count": sum(r["independent_probe_count"] for r in reports),
            "maximum_outward_upper_m": upper, "inward_numerical_upper_m": 0.,
            "maximum_outward_by_body_m": {b["id"]: body_outward_budget(settings, b["id"]) for b in expected},
            "ball_outward_checks": ball_outward_checks,
            "maximum_fk_matrix_difference": frame_error, "formal_interval_certificate": False,
            "checks": ["source and scene identities", "JSON/CSV/URDF equality", "unchanged joint chain",
                       "ASD grid center replay", "complete-ball convex-union outward bounds" if ball_outward_checks else "source-convex outward bounds", "independent probes",
                       "full-volume adaptive box cover"]}


def audit_precision(model_path: Path) -> dict:
    model = read_json(model_path)
    validation_path = model_path.parent / "validation.json"
    validation = read_json(validation_path)
    if not validation["passed"] or validation["model_sha256"] != digest(model_path):
        raise ValueError("run the serialized model validator first")
    rows = []
    for body in model["bodies"]:
        refs = references_for(body)
        candidates = []
        for sphere in body["spheres"]:
            center = np.asarray(sphere["center_m"])
            ref = refs[sphere["source_piece"]]
            signed = ref["planes"][:, :3] @ center + ref["planes"][:, 3]
            face = int(np.argmax(signed))
            if signed[face] <= 0:
                normal, depth = ref["planes"][face, :3], -float(signed[face])
            else:
                nearest, distance, _ = trimesh.proximity.closest_point_naive(ref["surface"], center[None, :])
                normal, depth = (center - nearest[0]) / distance[0], -float(distance[0])
            candidates.append((max(0., sphere["radius_m"] - depth), sphere["id"],
                               center + sphere["radius_m"] * normal))
        candidates.sort(key=lambda row: (-row[0], row[1]))
        upper, lower, witness = candidates[0][0], -math.inf, None
        union_policy = body.get("radius_policy") == "per_link_convex_union"
        if union_policy:
            checks = [r for r in validation["ball_outward_checks"] if r["body"] == body["id"]]
            if {r["sphere_id"] for r in checks} != {s["id"] for s in body["spheres"]}:
                raise ValueError("whole-ball outward inventory mismatch")
            upper = max(r["upper_m"] for r in checks)
        for bound, sphere_id, point in candidates:
            if bound < lower - 1e-12:
                break
            distance, nearest = distance_to_union(point, refs)
            if distance > lower:
                lower = distance
                witness = {"sphere_id": sphere_id, "point_in_link_m": point.tolist(),
                           "closest_reference_point_in_link_m": nearest.tolist()}
            if upper - lower <= 1e-10:
                break
        if lower > upper + 1e-10:
            raise ValueError("outward witness exceeds analytic source bound")
        cap = body_outward_budget(model["precision_cover"], body["id"])
        if upper > cap + 1e-12:
            raise ValueError(f"outward audit exceeds budget for {body['id']}")
        rows.append({"body": body["id"], "sphere_count": len(body["spheres"]), "outward_budget_m": cap,
                     "outward_analytic_upper_m": upper, "outward_witness_distance_m": lower,
                     "outward_upper_method": "complete-ball convex-union bound" if union_policy else "source-convex inscribed-ball bound",
                     "witness": witness, "inward_numerical_upper_m": 0.})
    return {"model_sha256": digest(model_path), "sphere_count": model["sphere_count"],
            "reference": "per-link union of URDF-declared convex-piece vertex hulls",
            "maximum_link_outward_upper_m": max(r["outward_analytic_upper_m"] for r in rows),
            "maximum_link_outward_witness_m": max(r["outward_witness_distance_m"] for r in rows),
            "maximum_link_inward_numerical_upper_m": 0., "formal_interval_certificate": False,
            "inward_evidence": "hash-matched full-volume adaptive convex-box validation",
            "validation_report_sha256": digest(validation_path), "bodies": rows}


def native_worker(request_path: Path, directory: Path) -> None:
    resource.setrlimit(resource.RLIMIT_AS, (6 * 1024**3, 6 * 1024**3))
    job = read_json(request_path)
    sys.path.insert(0, job["asd_project"])
    from methods.method_01_spheres.runner import run_one, runtime_info
    if runtime_info() != job["native"]:
        raise ValueError("native ASD runtime changed")
    source = REPO / job["source"]["path"]
    if digest(source) != job["source"]["sha256"]:
        raise ValueError("native input hash mismatch")
    report = run_one(source, directory / "asd", spacing=job["spacing_m"], outward=job["fitting_outward_m"],
                     inward=0., time_limit=job["solver_seconds"], backend="cpsat",
                     max_cells=job["maximum_grid_cells"])
    write_json(directory / "completed.json", {"request": job, "report": report,
                                              "result_sha256": digest(directory / "asd/result.json")})


def assemble_body(original: dict, cache: Path, maximum: float, reserve: float, first_id: int) -> tuple[dict, int]:
    body = copy.deepcopy(original)
    refs = references_for(body)
    body["spheres"] = []
    sphere_id = first_id
    for piece in body["pieces"]:
        directory = cache / piece["precision_job_key"]
        raw = read_json(directory / "asd/result.json")
        complete = read_json(directory / "completed.json")
        if complete["result_sha256"] != digest(directory / "asd/result.json"):
            raise ValueError("native result changed before assembly")
        centers = transform([b["center_m"] for b in raw["balls"]], np.asarray(piece["T_body_mesh"]))
        depth = source_clearance(centers, refs[piece["path"]])
        radius = depth + maximum - reserve
        if np.any(radius <= 0):
            raise ValueError("ASD center is outside the admissible outward offset")
        piece.update({"asd_ball_count": len(raw["balls"]), "asd_optimal": raw["optimal"],
                      "asd_count_bounds": [raw["lower_bound"], raw["upper_bound"]],
                      "raw_result_sha256": complete["result_sha256"], "native_run": complete["report"]})
        for i, ball in enumerate(raw["balls"]):
            body["spheres"].append({"id": sphere_id, "center_m": centers[i].tolist(),
                "radius_m": float(radius[i]), "raw_radius_m": ball["radius_m"],
                "source_piece": piece["path"], "source_ball_index": i})
            sphere_id += 1
    return body, sphere_id


def cached_reduction(body: dict, settings: dict, folder: Path) -> tuple[dict, dict]:
    key = hashlib.sha256(json.dumps([body, settings], sort_keys=True).encode()).hexdigest()
    path = folder / (key[:20] + ".json")
    if path.exists():
        saved = read_json(path)
        candidate = saved["body"]
        original = {s["id"]: s for s in body["spheres"]}
        selected = candidate["spheres"]
        if (saved["input_sha256"] != key or
                {k: v for k, v in candidate.items() if k != "spheres"} !=
                {k: v for k, v in body.items() if k != "spheres"} or
                len({s["id"] for s in selected}) != len(selected) or
                any(original.get(s["id"]) != s for s in selected)):
            raise ValueError("invalid cached sphere subset")
        check_body(candidate, settings)
        return candidate, saved["report"]
    candidate, report = reduce_precision_body(body, settings)
    report["selection_tool_sha256"] = digest(Path(__file__))
    temporary = path.with_suffix(f".{os.getpid()}.json")
    write_json(temporary, {"input_sha256": key, "body": candidate, "report": report})
    temporary.replace(path)
    return candidate, report


def build(args) -> None:
    bodies, urdf, scene = inventory(SCENE_DEFAULT)
    sys.path.insert(0, str(ASD_DEFAULT))
    from methods.method_01_spheres.runner import runtime_info, source_info
    provenance = {"source": source_info(), "runtime": runtime_info()}
    settings = {"method": "source_convex_outward_budget_then_adaptive_cover",
                "maximum_outward_m": args.maximum, "numeric_reserve_m": 1e-6,
                "minimum_extent_m": .000025, "maximum_boxes_per_piece": 2_000_000,
                "sphere_centers": "external ASD; no hand-placed repair balls"}
    jobs = []
    for body in bodies:
        for piece in body["pieces"]:
            job = {"source": {k: piece[k] for k in ("path", "sha256")}, "spacing_m": args.spacing,
                   "fitting_outward_m": args.fitting_outward, "solver_seconds": args.solver_seconds,
                   "maximum_grid_cells": 25_000_000, "native": provenance["runtime"],
                   "asd_source": provenance["source"], "asd_project": str(ASD_DEFAULT)}
            key = hashlib.sha256(json.dumps(job, sort_keys=True).encode()).hexdigest()[:20]
            piece["precision_job_key"] = key
            jobs.append((job, args.cache / key))
    environment = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
    def run(task):
        job, directory = task
        directory.mkdir(parents=True, exist_ok=True)
        completed = directory / "completed.json"
        if not completed.exists():
            if (directory / "asd").exists():
                raise ValueError(f"incomplete native job, inspect {directory}")
            write_json(directory / "request.json", job)
            command = [sys.executable, str(Path(__file__).resolve()), "_worker", "--request",
                       str(directory / "request.json"), "--directory", str(directory)]
            with (directory / "worker.log").open("w") as stream:
                result = subprocess.run(command, env=environment, stdout=stream, stderr=subprocess.STDOUT,
                                        timeout=600, check=False)
            if result.returncode:
                raise ValueError(f"native ASD failed: {directory / 'worker.log'}")
        saved = read_json(completed)
        if saved["request"] != job or digest(directory / "asd/result.json") != saved["result_sha256"]:
            raise ValueError("native cache identity mismatch")
        print(f"ASD {Path(job['source']['path']).name}: {saved['report']['ball_count']} candidates; "
              f"{saved['report']['wall_seconds']:.2f} s", flush=True)
    with ThreadPoolExecutor(max_workers=args.workers) as executor:
        list(executor.map(run, jobs))
    if args.native_only:
        return
    model = {"format": "microi_mpc.offline_sphere_model.v1", "robot": "Agilebot_GBT_C12A",
             "units": {"length": "m", "joint": "rad"}, "purpose": "offline precision asset; not runtime default",
             "coordinate_convention": "sphere centers in named link frames; URDF joint coordinates",
             "reference_geometry": "URDF-declared convex-piece vertex hulls", "scene": scene,
             "scope": "bare arm including base; mounted tools excluded",
             "arm_urdf": urdf.relative_to(REPO).as_posix(), "arm_urdf_sha256": digest(urdf),
             "asd": provenance, "parameters": {"spacing_m": args.spacing, "outward_m": args.fitting_outward,
                                               "inward_m": 0., "solver_seconds_per_piece": args.solver_seconds},
             "generation": {"tool_sha256": digest(Path(__file__)), "native_workers": args.workers,
                            "native_solver_threads_per_worker": 1, "maximum_grid_cells_per_piece": 25_000_000,
                            "native_worker_address_space_limit_bytes": 6 * 1024**3,
                            "blas_threads_environment": os.environ.get("OPENBLAS_NUM_THREADS")},
             "precision_cover": settings, "bodies": [], "coverage": {
                 "numerical_volume_cover_checked": True, "formal_interval_certificate": False,
                 "basis": "adaptive convex-box cover after continuous-source outward radius assignment"}}
    sphere_id = 0
    selection = []
    for original in bodies:
        body, sphere_id = assemble_body(original, args.cache, args.maximum, settings["numeric_reserve_m"], sphere_id)
        body, report = cached_reduction(body, settings, args.cache.parent / "reductions")
        report.update({"body": body["id"], "input_count": sum(p["asd_ball_count"] for p in body["pieces"]),
                       "output_count": len(body["spheres"]), "scope": "fixed ASD centers and assigned radii; "
                           "probe reserves and generated whole-box constraints; full-volume check required; "
                           "not a minimum over arbitrary continuous covers"})
        selection.append(report)
        model["bodies"].append(body)
        print(f"Cover/reduce {body['id']}: {report['input_count']} -> {len(body['spheres'])} spheres", flush=True)
    new_id = 0
    for body in model["bodies"]:
        for sphere in body["spheres"]:
            sphere["candidate_id"] = sphere["id"]
            sphere["id"] = new_id
            new_id += 1
    model["sphere_count"] = new_id
    model["selection"] = {"method": "probe_and_box_constraint_generation_with_volume_validation", "bodies": selection,
                          "input_sphere_count": sphere_id, "output_sphere_count": new_id}
    stage = args.cache.parent / "precision-export-check"
    write_model(model, stage)
    validation = validate_precision(stage / "model.json")
    write_json(stage / "validation.json", validation)
    geometry = audit_precision(stage / "model.json")
    if geometry["maximum_link_outward_upper_m"] > args.maximum:
        raise ValueError("outward audit failed")
    write_model(model, args.output)
    write_json(args.output / "validation.json", validation)
    write_json(args.output / "geometry_error.json", geometry)
    write_json(args.output / "selection.json", model["selection"])
    preview(args.output / "model.json", args.output / "preview.html")
    table = "\n".join(f"| {b['body']} | {b['sphere_count']} | {b['outward_analytic_upper_m'] * 1000:.6f} |"
                      for b in geometry["bodies"])
    (args.output / "README.md").write_text(
        f"# C12A 本体：最大外凸 {args.maximum * 1000:g} mm 的重新分解资产\n\n"
        f"使用外部 ASD 重新生成球心，当前共 **{new_id} 球**，含固定底座；不含挂载工具。\n"
        f"外凸数值上界 **{geometry['maximum_link_outward_upper_m'] * 1000:.6f} mm**，"
        f"小于 {args.maximum * 1000:g} mm；实体覆盖复核给出的内凹数值上界为 0，未作区间算术认证。\n\n"
        "| 连杆 | 球数 | 外凸数值上界，mm |\n| --- | ---: | ---: |\n" + table + "\n\n"
        f"完整体积检查访问 {validation['visited_boxes']:,} 个自适应空间盒，未决为零；"
        f"另检查 {validation['independent_probe_count']:,} 个独立探针。\n\n"
        "- [主资产](model.json)、[CSV](spheres.csv)、[球 URDF](c12a_spheres.urdf)。\n"
        "- [交互预览](preview.html)：按连杆比较源凸块与新球集。\n"
        "- [覆盖与导出复核](validation.json)、[外凸/内凹](geometry_error.json)、[候选精简](selection.json)。\n"
        "- [方法与复现](../../../docs/c12a_sphere_model.md#8-最大外凸-2-mm-的重新分解)。\n\n"
        "此目录是独立精度资产；既有球/B 样条运行仍固定读取原 c12a 资产及其哈希。\n"
        "新资产尚未接入在线实验，原运行报告不能用于它。\n")
    print(f"PASS: {new_id} spheres; outward <= {geometry['maximum_link_outward_upper_m'] * 1000:.6f} mm; "
          f"{validation['visited_boxes']} adaptive boxes, no unresolved; {args.output}", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    generate = sub.add_parser("build")
    generate.add_argument("--output", type=Path, default=REPO / "assets/sphere_models/c12a_2mm")
    generate.add_argument("--cache", type=Path, default=REPO / "build-deps/c12a-spheres/precision-2mm/jobs")
    generate.add_argument("--maximum", type=float, default=.002)
    generate.add_argument("--spacing", type=float, default=.00075)
    generate.add_argument("--fitting-outward", type=float, default=.0005)
    generate.add_argument("--solver-seconds", type=float, default=5.)
    generate.add_argument("--workers", type=int, choices=(1, 2), default=2)
    generate.add_argument("--native-only", action="store_true")
    check = sub.add_parser("validate")
    check.add_argument("--model", type=Path, default=REPO / "assets/sphere_models/c12a_2mm/model.json")
    worker = sub.add_parser("_worker")
    worker.add_argument("--request", type=Path, required=True)
    worker.add_argument("--directory", type=Path, required=True)
    args = parser.parse_args()
    if args.action == "_worker":
        native_worker(args.request, args.directory)
    elif args.action == "validate":
        report = validate_precision(args.model)
        write_json(args.model.parent / "validation.json", report)
        write_json(args.model.parent / "geometry_error.json", audit_precision(args.model))
        print(f"PASS: {report['sphere_count']} spheres; {report['visited_boxes']} full-volume boxes")
    else:
        if (not all(math.isfinite(v) for v in (args.maximum, args.spacing, args.fitting_outward, args.solver_seconds)) or
                args.maximum <= 1e-6 or args.spacing <= 0 or args.fitting_outward < 0 or args.solver_seconds <= 0):
            parser.error("require finite maximum > 1 um, spacing/solver budget > 0, fitting outward >= 0")
        args.output, args.cache = args.output.resolve(), args.cache.resolve()
        build(args)


if __name__ == "__main__":
    main()
