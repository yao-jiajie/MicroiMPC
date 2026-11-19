#!/usr/bin/env python3
"""Offline ASD candidate selection with a continuous-source outward budget.

The external ASD native library generates the candidate grid and solves binary
set cover. Radius assignment happens before selection. Candidate construction,
greedy repair, and validation are outside the separately recorded master-solver
budget. No runtime geometry or sealed field manifest is changed.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time

if __name__ == "__main__":
    for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ[name] = "1"

import numpy as np
from scipy.spatial import cKDTree
from reduce_c12a_sphere_model import select_spheres

from build_c12a_sphere_precision import (
    ASD_DEFAULT, REPO, SCENE_DEFAULT, adaptive_cover, audit_precision, check_body,
    digest, independent_probes, inventory, minimum_gap, preview, read_json,
    references_for, source_clearance, transform, validate_precision, write_json,
    write_model,
)

UNIT = 1e-6
POINT_RESERVE = .0001


def integer_problem(balls, points):
    """Reserve for both rounded coordinates as well as the coverage margin."""
    centers = np.ascontiguousarray(np.rint(balls[:, :3] / UNIT), dtype=np.int32)
    targets = np.ascontiguousarray(np.rint(points / UNIT), dtype=np.int32)
    radius = balls[:, 3] - POINT_RESERVE - 2 * math.sqrt(3) * UNIT
    if np.any(radius <= 0):
        raise ValueError("candidate radius is too small for the witness reserve")
    radius2 = np.ascontiguousarray(np.floor((radius / UNIT) ** 2), dtype=np.int64)
    return centers, radius2, targets


def farthest(points, count, existing=None):
    distance = np.full(len(points), np.inf)
    if existing is not None:
        for p in existing:
            distance = np.minimum(distance, np.sum((points - p) ** 2, axis=1))
    ids = []
    for _ in range(min(count, len(points))):
        index = int(np.argmax(distance))
        if distance[index] < 0:
            break
        ids.append(index)
        distance = np.minimum(distance, np.sum((points - points[index]) ** 2, axis=1))
        distance[ids] = -1
    return ids


def original_grid(piece, args, native):
    """Reuse source sampling, never the stopped run's selected sphere centers."""
    grid_cache = getattr(args, "grid_cache", None) or args.cache / "grids"
    grid_spacing = getattr(args, "grid_spacing", .00075)
    saved = grid_cache / (piece["sha256"][:20] + ".npz")
    stamp = saved.with_suffix(".json")
    if saved.exists() and stamp.exists():
        metadata = read_json(stamp)
        if metadata["source_sha256"] != piece["sha256"] or digest(saved) != metadata["grid_sha256"]:
            raise ValueError("cached candidate-grid identity mismatch")
        grid = dict(np.load(saved))
        if abs(float(grid["spacing"]) - grid_spacing) > 1e-12:
            raise ValueError("cached candidate-grid spacing mismatch")
        return grid, metadata
    # The previous ASD job has an expensive SDF of the identical input mesh.
    # Verify its serialized identity and independently check every retained
    # candidate against the convex reference before using it below.
    old_jobs = REPO / "build-deps/c12a-spheres/precision-2mm/jobs"
    for directory in sorted(old_jobs.glob("*")):
        completed = directory / "completed.json"
        grid_path = directory / "asd/grid.npz"
        if not completed.exists() or not grid_path.exists():
            continue
        record = read_json(completed)
        if record["request"]["source"] != {k: piece[k] for k in ("path", "sha256")}:
            continue
        result_path = directory / "asd/result.json"
        raw = read_json(result_path)
        if abs(raw["spacing_m"] - grid_spacing) > 1e-12:
            continue
        if (digest(result_path) != record["result_sha256"] or
                raw["mesh"]["input_sha256"] != piece["sha256"]):
            raise ValueError("source sampling cache identity mismatch")
        grid = dict(np.load(grid_path))
        if (grid["sdf"].shape != tuple(raw["grid_shape"]) or
                grid["origin"].tolist() != raw["grid_origin_m"] or
                float(grid["spacing"]) != raw["spacing_m"]):
            raise ValueError("source sampling grid metadata mismatch")
        metadata = {"source_sha256": piece["sha256"], "sampling_origin": "cached external ASD SDF",
                    "source_job_result_sha256": digest(result_path)}
        break
    else:
        grid, mesh = native.grid_from_mesh(str(REPO / piece["path"]), grid_spacing, 0., 0.,
                                          log=lambda line: print(line, flush=True))
        grid = {k: np.asarray(v) for k, v in grid.items()}
        metadata = {"source_sha256": piece["sha256"], "sampling_origin": "external ASD grid_from_mesh",
                    "mesh": mesh}
    saved.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(saved, **grid)
    metadata["grid_sha256"] = digest(saved)
    write_json(stamp, metadata)
    return grid, metadata


def candidates(piece, ref, args, native, stride=3):
    grid, metadata = original_grid(piece, args, native)
    h = float(grid["spacing"]) * stride
    origin = np.asarray(grid["origin"])
    index, _, _ = native.grid_candidates(np.ascontiguousarray(grid["sdf"][::stride, ::stride, ::stride]),
                                         origin.tolist(), h, 0., 0.)
    centers = transform(index * h + origin, np.asarray(piece["T_body_mesh"]))
    depth = (np.concatenate([source_clearance(centers[i:i + 8192], ref)
                            for i in range(0, len(centers), 8192)]) if len(centers) else np.empty(0))
    inside = depth >= 0
    centers, index, depth = centers[inside], index[inside], depth[inside]
    balls = np.column_stack((centers, depth + args.maximum - 1e-6))
    metadata = {**metadata, "grid_origin_m": origin.tolist(), "candidate_spacing_m": h,
                "stride": stride, "candidate_count": len(balls)}
    return balls, index, metadata


def ensure_witness_cover(points, balls, provenance, pieces, refs, args, native):
    """Add only ASD fine-grid candidates needed by unsupported witnesses."""
    _, neighbors = cKDTree(balls[:, :3]).query(points, k=min(8, len(balls)))
    if neighbors.ndim == 1:
        neighbors = neighbors[:, None]
    nearest = balls[neighbors]
    radius = nearest[:, :, 3] - POINT_RESERVE - 4e-6
    supported = np.any(np.linalg.norm(points[:, None, :] - nearest[:, :, :3], axis=2) <= radius, axis=1)
    # Nearest-center checks only establish coverage. They never establish a
    # missing point; retry all candidates before adding any fine-grid centers.
    pending = points[~supported]
    if not len(pending):
        return balls, provenance
    gap = minimum_gap(pending, np.column_stack((balls[:, :3], balls[:, 3] - POINT_RESERVE - 4e-6)))
    missing = pending[gap > 0]
    if not len(missing):
        return balls, provenance
    # Fine candidates remain generated by ASD; no hand-placed repair centers.
    best_margin = np.full(len(missing), -np.inf)
    chosen = [None] * len(missing)
    for pindex, piece in enumerate(pieces):
        fine, indices, _ = candidates(piece, refs[piece["path"]], args, native, stride=1)
        if not len(fine):
            continue
        for i, point in enumerate(missing):
            margins = fine[:, 3] - np.linalg.norm(fine[:, :3] - point, axis=1)
            j = int(np.argmax(margins))
            if margins[j] > best_margin[i]:
                best_margin[i] = margins[j]
                chosen[i] = (fine[j], (pindex, tuple(int(v) for v in indices[j]), 1))
    if np.min(best_margin) <= POINT_RESERVE + 4e-6:
        raise ValueError("ASD fine candidate pool cannot cover the geometric witnesses")
    known = {tuple(row[:3]) for row in balls}
    extra, origins = [], []
    for ball, source in chosen:
        key = tuple(ball[:3])
        if key not in known:
            known.add(key)
            extra.append(ball)
            origins.append(source)
    print(f"Fine candidate repair: {len(missing)} witnesses, {len(extra)} additional centers", flush=True)
    return np.vstack((balls, extra)), provenance + origins


def select_cover(balls, points, native, seconds, threads, rounds=12, initial=(), pool=()):
    """Use ASD primitives; start each master budget after matrix construction."""
    centers, radius2, targets = integer_problem(balls, points)
    started = time.perf_counter()
    best = list(native.repair_cover(centers, radius2, targets, list(initial)))
    repair_seconds = time.perf_counter() - started
    active = farthest(points, 96)
    solver_seconds = preparation_seconds = 0.
    pooled = set(best) | set(pool)
    history = []
    for iteration in range(rounds):
        master_budget = seconds * .7 if rounds > 0 else 0.
        if solver_seconds >= master_budget:
            break
        start = time.perf_counter()
        packed = native.signatures(centers, radius2, np.ascontiguousarray(targets[active]))
        matrix = native.reduce_columns(packed, len(active))
        preparation_seconds += time.perf_counter() - start
        remaining = max(.001, master_budget - solver_seconds)
        result = native.solve_cover(matrix["rows"], matrix["cols"], matrix["colptr"].tolist(),
                                    matrix["colrows"].tolist(), min(8., remaining), "cpsat", threads)
        solver_seconds += result["native_seconds"]
        preparation_seconds += result["construction_seconds"]
        selected = [int(matrix["representatives"][i]) for i in result["chosen"]]
        covered = native.covered_by(centers, radius2, targets, selected).astype(bool)
        start = time.perf_counter()
        repaired = list(native.repair_cover(centers, radius2, targets, selected))
        repair_seconds += time.perf_counter() - start
        pooled.update(selected)
        pooled.update(repaired)
        if len(repaired) < len(best):
            best = repaired
        state = {"round": iteration + 1, "witnesses": len(active), "reduced_candidates": matrix["cols"],
                 "lower_bound": result["lower_bound"], "master_balls": len(selected),
                 "uncovered_probes": int(np.sum(~covered)), "feasible_upper": len(best),
                 "native_solver_seconds": result["native_seconds"], "status": result["status"]}
        history.append(state)
        print(f"  master {iteration + 1}: {len(active)} rows, bounds [{result['lower_bound']}, {len(best)}], "
              f"{state['uncovered_probes']} uncovered probes", flush=True)
        if np.all(covered) and len(selected) == result["lower_bound"]:
            best = selected
            break
        missing_ids = np.flatnonzero(~covered)
        if not len(missing_ids):
            break
        fresh = farthest(points[missing_ids], 96, points[active])
        active = sorted(set(active) | set(missing_ids[fresh].tolist()))
    # Restricted-pool polishing is a separate ASD exact-cover call. Its bound
    # belongs to this pool; it is never advertised as a global ball-count bound.
    witness_lower = max((r["lower_bound"] for r in history), default=1)
    if seconds - solver_seconds > 1 and witness_lower < len(best):
        start = time.perf_counter()
        best = list(native.polish_cover(centers, radius2, targets, sorted(pooled), best,
                                       seconds - solver_seconds, "cpsat", threads))
        polish_seconds = time.perf_counter() - start
    else:
        polish_seconds = 0.
    if not np.all(native.covered_by(centers, radius2, targets, best)):
        raise ValueError("ASD selected cover failed independent integer replay")
    return best, {"history": history, "master_native_seconds": solver_seconds,
                  "matrix_preparation_seconds": preparation_seconds, "greedy_repair_seconds": repair_seconds,
                  "restricted_polish_wall_seconds": polish_seconds,
                  "pool_candidate_indices": sorted(pooled),
                  "lower_bound": max((r["lower_bound"] for r in history), default=1),
                  "upper_bound": len(best), "optimality_scope": "fixed ASD candidate pool and witness reserve only"}


def fit_body(original, args, native):
    refs = references_for(original)
    all_balls, provenance, samples, grids = [], [], [], []
    for pindex, piece in enumerate(original["pieces"]):
        balls, indices, metadata = candidates(piece, refs[piece["path"]], args, native,
                                              stride=args.candidate_stride)
        all_balls.append(balls)
        provenance.extend((pindex, tuple(int(v) for v in index), args.candidate_stride) for index in indices)
        samples.append(independent_probes(refs[piece["path"]]))
        grids.append(metadata)
    balls, points = np.vstack(all_balls), np.vstack(samples)
    if not len(balls):
        raise ValueError("ASD candidate set is empty; use a smaller candidate stride or grid spacing")
    rounds, reports, selected, pool = [], [], [], []
    checkpoint = args.cache / (original["id"] + "-initial.npz")
    if checkpoint.exists():
        saved = dict(np.load(checkpoint))
        lookup = {tuple(b): i for i, b in enumerate(balls)}
        selected = [lookup[tuple(b)] for b in saved["balls"][saved["selected"]] if tuple(b) in lookup]
        pool = selected.copy()
    for iteration in range(32):
        balls, provenance = ensure_witness_cover(points, balls, provenance, original["pieces"], refs, args, native)
        print(f"{original['id']} geometry round {iteration + 1}: {len(balls)} candidates, {len(points)} probes", flush=True)
        if not selected:
            selected, selection = select_cover(balls, points, native, args.solver_seconds, args.threads)
        else:
            # A point-cover polish may remove a sphere still needed between
            # witnesses. During geometric repair retain the complete previous
            # cover; taking the union makes this stage monotone in volume.
            ci, r2, pi = integer_problem(balls, points)
            start = time.perf_counter()
            repaired = native.repair_cover(ci, r2, pi, selected)
            previous_count = len(selected)
            selected = sorted(set(selected) | set(repaired))
            selection = {"mode": "monotone_geometric_repair", "previous_count": previous_count,
                         "upper_bound": len(selected), "added_balls": len(selected) - previous_count,
                         "lower_bound": 1, "repair_seconds": time.perf_counter() - start,
                         "pool_candidate_indices": sorted(set(pool) | set(selected))}
        pool = selection["pool_candidate_indices"]
        rounds.append(selection)
        np.savez(checkpoint, balls=balls, selected=selected, points=points)
        witnesses = []
        reports = []
        for piece in original["pieces"]:
            ref = refs[piece["path"]]
            report, _ = adaptive_cover(ref["vertices"], ref, balls[selected], witnesses=witnesses,
                maximum_witnesses=len(witnesses) + 16384)
            reports.append(report)
        print(f"{original['id']}: {len(selected)} balls; {len(witnesses)} unresolved-box witnesses", flush=True)
        if not witnesses:
            break
        # Group nearby failed boxes; their centers become point constraints.
        # The 0.1 mm reserve is larger than a final 25 um box half diagonal.
        witnesses = np.asarray(witnesses)
        _, unique = np.unique(np.rint(witnesses / .00005).astype(np.int64), axis=0, return_index=True)
        points = np.vstack((points, witnesses[unique]))
    else:
        raise ValueError("bounded geometric witness refinement did not converge")
    body = copy.deepcopy(original)
    body["spheres"] = []
    for piece, metadata in zip(body["pieces"], grids):
        piece.update({"asd_candidate_grid": metadata, "asd_ball_count": len(balls), "asd_optimal": False,
                      "asd_count_bounds": [rounds[-1]["lower_bound"], len(selected)]})
    for j in selected:
        pindex, index, stride = provenance[j]
        ball = balls[j]
        body["spheres"].append({"id": len(body["spheres"]), "center_m": ball[:3].tolist(),
            "radius_m": float(ball[3]), "raw_radius_m": float(ball[3] - POINT_RESERVE),
            "source_piece": body["pieces"][pindex]["path"], "source_ball_index": j,
            "asd_center_index": list(index), "asd_grid_stride": stride})
    report = {"body": body["id"], "candidate_count": len(balls), "sphere_count": len(selected),
              "witness_count": len(points), "geometry_rounds": rounds, "volume_checks": reports}
    return body, report


def holdout_audit(model):
    rows = []
    for body in model["bodies"]:
        balls = np.asarray([[*s["center_m"], s["radius_m"]] for s in body["spheres"]])
        for path, ref in references_for(body).items():
            # Different seed from every fitting pass; keep exact feature points
            # as well as the new random surface and interior samples.
            points = independent_probes(ref, seed=20261102)
            gap = minimum_gap(points, balls)
            worst = int(np.argmax(gap))
            rows.append({"body": body["id"], "source": path, "probe_count": len(points),
                         "maximum_gap_m": float(gap[worst]), "worst_point_m": points[worst].tolist()})
    passed = all(row["maximum_gap_m"] <= 0 for row in rows)
    if not passed:
        raise ValueError("independent holdout probes found an uncovered source point")
    return {"passed": passed, "seed": 20261102, "fitting_seed": 20261031,
            "probe_count": sum(r["probe_count"] for r in rows), "pieces": rows,
            "scope": "holdout probes; full-volume box validation is a separate mandatory check"}


def dense_refinement(body, report, args, native):
    """Polish all accumulated witnesses, then restore exact box coverage.

    This second pass may choose other ASD candidate centers. Any holes are
    repaired monotonically using the same source-bounded ASD candidate pool.
    A proposal is retained only if its fully checked ball count decreases.
    """
    checkpoint = args.cache / (body["id"] + "-initial.npz")
    if not checkpoint.exists():
        return body, report
    saved = dict(np.load(checkpoint))
    if "points" not in saved:
        return body, report
    balls, points = saved["balls"], saved["points"]
    old_ids = [s["source_ball_index"] for s in body["spheres"]]
    old_balls = np.asarray([[*s["center_m"], s["radius_m"]] for s in body["spheres"]])
    if not np.array_equal(balls[old_ids], old_balls):
        raise ValueError("dense-refinement checkpoint differs from the verified body")
    pool = sorted(set(report["geometry_rounds"][-1]["pool_candidate_indices"]) | set(old_ids))
    if len(pool) <= len(old_ids):
        return body, report
    start = time.perf_counter()
    ci, r2, pi = integer_problem(balls, points)
    print(f"Dense refinement {body['id']}: {len(old_ids)} balls, {len(pool)} centers, {len(points)} witnesses", flush=True)
    key = hashlib.sha256(json.dumps([body, digest(checkpoint)], sort_keys=True).encode()).hexdigest()[:20]
    proposal_file = args.cache / "dense" / (body["id"] + "-" + key + ".json")
    result_file = proposal_file.with_suffix(".verified.json")
    repair_file = proposal_file.with_suffix(".repair.npz")
    if result_file.exists():
        result = read_json(result_file)
        check_body(result["body"], {"minimum_extent_m": .000025, "maximum_boxes_per_piece": 2_000_000})
        return result["body"], result["report"]
    if proposal_file.exists():
        proposal = read_json(proposal_file)
        proposed = proposal["indices"]
    else:
        proposed = list(native.polish_cover(ci, r2, pi, pool, old_ids, 45., "cpsat", args.threads))
        proposal = {"indices": proposed, "solver_threads": args.threads, "solver_budget_s": 45.}
        write_json(proposal_file, proposal)
    if not set(proposed).issubset(pool) or not np.all(native.covered_by(ci, r2, pi, proposed)):
        raise ValueError("dense proposal failed native witness replay")
    print(f"Dense proposal {body['id']}: {len(old_ids)} -> {len(proposed)}; checking full volume", flush=True)
    detail = {"input_count": len(old_ids), "proposed_count": len(proposed), "pool_count": len(pool),
              "witness_count": len(points), "solver_budget_s": 45., "accepted": False}
    if len(proposed) >= len(old_ids):
        detail["seconds"] = time.perf_counter() - start
        report["dense_witness_refinement"] = detail
        return body, report
    refs = references_for(body)
    chosen = sorted(proposed)
    repair_points = points.copy()
    if repair_file.exists():
        repair_state = dict(np.load(repair_file))
        chosen = repair_state["chosen"].tolist()
        repair_points = repair_state["points"]
    complete = False
    try:
        for iteration in range(16):
            witnesses = []
            for ref in refs.values():
                adaptive_cover(ref["vertices"], ref, balls[chosen], witnesses=witnesses,
                               maximum_witnesses=len(witnesses) + 100_000, witness_margin=0.,
                               maximum_boxes=4_000_000)
            print(f"Dense repair {body['id']} {iteration + 1}: {len(chosen)} balls, {len(witnesses)} witnesses", flush=True)
            if not witnesses:
                complete = True
                break
            _, unique = np.unique(np.rint(np.asarray(witnesses) / .000025).astype(np.int64), axis=0, return_index=True)
            repair_points = np.vstack((repair_points, np.asarray(witnesses)[unique]))
            _, _, repair_targets = integer_problem(balls, repair_points)
            repaired = native.repair_cover(ci, r2, repair_targets, chosen)
            chosen = sorted(set(chosen) | set(repaired))
            np.savez(repair_file, chosen=chosen, points=repair_points)
            if len(chosen) >= len(old_ids):
                break
    except (ValueError, RuntimeError) as error:
        detail.update({"seconds": time.perf_counter() - start, "rejection": str(error)})
        report["dense_witness_refinement"] = detail
        print(f"Dense refinement {body['id']}: rejected; retained verified cover", flush=True)
        return body, report
    detail.update({"added_repair_spheres": len(chosen) - len(proposed), "output_count": len(chosen),
                   "repair_complete": complete})
    candidate = copy.deepcopy(body)
    if complete and len(chosen) < len(old_ids):
        original = {s["source_ball_index"]: s for s in body["spheres"]}
        candidate["spheres"] = []
        for index in chosen:
            if index in original:
                candidate["spheres"].append(original[index])
                continue
            center, radius = balls[index, :3], float(balls[index, 3])
            for piece in body["pieces"]:
                depth = float(source_clearance(center[None, :], refs[piece["path"]])[0])
                if depth < 0 or abs(radius - (depth + args.maximum - 1e-6)) > 1e-12:
                    continue
                matrix = np.asarray(piece["T_body_mesh"])
                local = (center - matrix[:3, 3]) @ matrix[:3, :3]
                grid = piece["asd_candidate_grid"]
                base_spacing = grid["candidate_spacing_m"] / grid["stride"]
                matched = None
                for stride in (grid["stride"], 1):
                    lattice = np.rint((local - grid["grid_origin_m"]) / (base_spacing * stride)).astype(int)
                    if np.all(lattice >= 0) and np.max(np.abs(local - (grid["grid_origin_m"] + lattice * base_spacing * stride))) < 1e-12:
                        matched = (lattice, stride)
                        break
                if matched is None:
                    continue
                candidate["spheres"].append({"id": index, "center_m": center.tolist(), "radius_m": radius,
                    "raw_radius_m": radius - POINT_RESERVE, "source_piece": piece["path"],
                    "source_ball_index": index, "asd_center_index": matched[0].tolist(), "asd_grid_stride": matched[1]})
                break
            else:
                raise ValueError("polished center does not belong to a declared ASD source grid")
        check_body(candidate, {"minimum_extent_m": .000025, "maximum_boxes_per_piece": 2_000_000})
        detail["accepted"] = True
        body = candidate
        report["sphere_count"] = len(chosen)
    detail["seconds"] = time.perf_counter() - start
    report["dense_witness_refinement"] = detail
    if detail["accepted"]:
        write_json(result_file, {"body": body, "report": report})
    print(f"Dense refinement {body['id']}: {detail}", flush=True)
    return body, report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--body", choices=("base_link", "link1", "link2", "link3", "link4", "link5", "link6"))
    parser.add_argument("--maximum", type=float, default=.010)
    parser.add_argument("--candidate-stride", type=int, default=8,
                        help="ASD 0.75 mm sampling stride; 8 gives 6 mm initial candidate spacing")
    parser.add_argument("--solver-seconds", type=float, default=90.)
    parser.add_argument("--threads", type=int, choices=(1, 2, 4, 8), default=4)
    parser.add_argument("--cache", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.maximum) or args.maximum <= POINT_RESERVE + 1e-6 or not math.isfinite(args.solver_seconds) or args.solver_seconds <= 0 or args.candidate_stride < 1:
        parser.error("require a finite outward budget > witness reserve and a positive solver budget")
    tag = f"{args.maximum * 1000:g}mm"
    args.cache = args.cache or REPO / "build-deps/c12a-spheres" / ("continuous-" + tag)
    args.output = args.output or REPO / "assets/sphere_models" / ("c12a_" + tag)
    args.cache.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(ASD_DEFAULT))
    from methods.method_01_spheres.runner import runtime_info, source_info
    from ball_decompose.solver import _load_native
    native = _load_native()
    bodies, urdf, scene = inventory(SCENE_DEFAULT)
    settings = {"method": "source_convex_outward_budget_then_adaptive_cover", "maximum_outward_m": args.maximum,
                "numeric_reserve_m": 1e-6, "minimum_extent_m": .000025, "maximum_boxes_per_piece": 2_000_000,
                "sphere_centers": "external ASD grid candidates; continuous-source radii before native set cover",
                "witness_reserve_m": POINT_RESERVE, "integer_coordinate_unit_m": UNIT,
                "candidate_stride": args.candidate_stride}
    identity = {"tool_sha256": digest(Path(__file__)), "coverage_tool_sha256": digest(REPO / "tools/build_c12a_sphere_precision.py"),
                "settings": settings, "solver_seconds": args.solver_seconds, "threads": args.threads,
                "asd": {"source": source_info(), "runtime": runtime_info()}}
    completed, selections = [], []
    for original in bodies:
        if args.body and original["id"] != args.body:
            continue
        key = hashlib.sha256(json.dumps([identity, original], sort_keys=True).encode()).hexdigest()
        path = args.cache / "bodies" / (original["id"] + "-" + key[:20] + ".json")
        if path.exists():
            saved = read_json(path)
            if saved["identity"] != identity:
                raise ValueError("cached body configuration mismatch")
            body, report = saved["body"], saved["report"]
        else:
            # A fully checked body remains usable after assembly-only changes.
            # Retain its actual generation identity and recheck source geometry.
            for previous in sorted((args.cache / "bodies").glob(original["id"] + "-*.json")):
                saved = read_json(previous)
                old_identity = saved["identity"]
                fields = ("settings", "solver_seconds", "threads", "asd")
                fields_match = all(old_identity[k] == identity[k] for k in fields)
                old_pieces = [{k: p[k] for k in ("path", "sha256", "T_body_mesh")} for p in saved["body"]["pieces"]]
                if fields_match and old_pieces == original["pieces"] and saved["body"]["id"] == original["id"]:
                    body, report = saved["body"], saved["report"]
                    check_body(body, settings)
                    report["fit_generation_identity"] = old_identity
                    break
            else:
                body, report = fit_body(original, args, native)
                check_body(body, settings)
                report["fit_generation_identity"] = identity
            write_json(path, {"identity": identity, "body": body, "report": report})
        completed.append(body)
        selections.append(report)
        print(f"PASS {body['id']}: {len(body['spheres'])} balls, outward <= {(args.maximum - 1e-6) * 1000:.6f} mm", flush=True)
    if args.body:
        return
    for i, (body, report) in enumerate(zip(completed, selections)):
        completed[i], selections[i] = dense_refinement(body, report, args, native)
    for body, report in zip(completed, selections):
        checked, signatures = check_body(body, settings, signatures=True)
        keep, reduction = select_spheres(signatures, len(body["spheres"]), 8.)
        reduction["fixed_box_subset_optimal"] = reduction.pop("fixed_candidate_grid_optimal")
        before = len(body["spheres"])
        body["spheres"] = [body["spheres"][i] for i in keep]
        report["verified_box_subset"] = {**reduction, "input_count": before, "output_count": len(keep),
                                         "scope": "fixed final balls and a sufficient full-volume box partition"}
        report["sphere_count"] = len(keep)
        print(f"Verified subset {body['id']}: {before} -> {len(keep)} balls", flush=True)
    next_id = 0
    for body in completed:
        for sphere in body["spheres"]:
            sphere["id"] = next_id
            next_id += 1
    model = {"format": "microi_mpc.offline_sphere_model.v1", "robot": "Agilebot_GBT_C12A",
             "units": {"length": "m", "joint": "rad"}, "purpose": "offline precision asset; not runtime default",
             "coordinate_convention": "sphere centers in named link frames; URDF joint coordinates",
             "reference_geometry": "URDF-declared convex-piece vertex hulls", "scene": scene,
             "scope": "bare arm including base; mounted tools excluded", "arm_urdf": urdf.relative_to(REPO).as_posix(),
             "arm_urdf_sha256": digest(urdf), "asd": identity["asd"], "generation": identity,
             "parameters": {"spacing_m": .00075 * args.candidate_stride, "outward_m": args.maximum, "inward_m": 0.},
             "precision_cover": settings, "bodies": completed, "sphere_count": next_id,
             "coverage": {"numerical_volume_cover_checked": True, "formal_interval_certificate": False,
                          "basis": "continuous-source radii before ASD selection, adaptive full-volume validation"},
             "selection": {"bodies": selections, "input_sphere_count": sum(r["candidate_count"] for r in selections),
                           "output_sphere_count": next_id}}
    stage = args.cache / "export-check"
    write_model(model, stage)
    validation = validate_precision(stage / "model.json")
    write_json(stage / "validation.json", validation)
    geometry = audit_precision(stage / "model.json")
    holdout = holdout_audit(model)
    holdout["model_sha256"] = digest(stage / "model.json")
    write_model(model, args.output)
    write_json(args.output / "validation.json", validation)
    write_json(args.output / "geometry_error.json", geometry)
    write_json(args.output / "holdout.json", holdout)
    write_json(args.output / "selection.json", {"model_sha256": digest(args.output / "model.json"),
                                                **model["selection"]})
    preview(args.output / "model.json", args.output / "preview.html")
    table = "\n".join(f"| {b['id']} | {len(b['spheres'])} |" for b in completed)
    moving = sum(len(b["spheres"]) for b in completed if b["id"] != "base_link")
    (args.output / "README.md").write_text(
        f"# C12A 本体：{args.maximum * 1000:g} mm 最大外凸的离线球模型\n\n"
        "MicroiMPC 是关节空间目标跟踪与局部避障库。本目录是示例机器人 JBT C12A 的独立离线近似资产，"
        "包含底座和六个运动连杆，不含挂载工具；未替换产品默认 MORA 几何或旧球/B 样条实验。\n\n"
        f"当前共 **{next_id} 球**，其中运动球 **{moving}**；最大外凸数值上界 "
        f"**{geometry['maximum_link_outward_upper_m'] * 1000:.6f} mm**。"
        "完整实体覆盖的内凹数值上界为 **0 mm**，未作区间算术认证。\n\n"
        "| 连杆 | 球数 |\n| --- | ---: |\n" + table + "\n\n"
        f"导出后覆盖复核访问 {validation['visited_boxes']:,} 个自适应空间盒，未决为零；"
        f"另外验证 {holdout['probe_count']:,} 个不同随机种子的保留探针。"
        "数量优化采用有限预算，结果不代表任意球心与半径下的全局最少球数。\n\n"
        "- [主资产](model.json)、[CSV](spheres.csv)、[球 URDF](c12a_spheres.urdf)。\n"
        "- [交互预览](preview.html)：源凸体与球集按连杆对照。\n"
        "- [导出复核](validation.json)、[外凸/内凹](geometry_error.json)、"
        "[独立探针](holdout.json)、[数量选择](selection.json)。\n"
        "- [算法与复现](../../../docs/c12a_sphere_model.md)。\n\n"
        "原场系数描述相同静态环境，但新球心的查询域与运行性能尚须独立复核；不能复用原667球的计时报告。\n")
    print(f"PASS {next_id} balls; {validation['visited_boxes']} full-volume boxes; {args.output}", flush=True)


if __name__ == "__main__":
    main()
