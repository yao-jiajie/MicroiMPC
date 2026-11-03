#!/usr/bin/env python3
"""Delete redundant offline spheres without moving centers or enlarging radii.

For each link, solve a binary set cover on the same convex-volume lattice used
by the asset checker. A lattice point may be covered by any sphere of that link,
including one originating in another declared convex piece. Each selected sphere
must cover its assigned grid point with a half-cell-diagonal reserve.
"""

from __future__ import annotations

import argparse
import copy
import heapq
import math
from pathlib import Path
import time

import numpy as np
import scipy
from scipy.optimize import Bounds, LinearConstraint, milp
from scipy.sparse import csr_matrix
from scipy.spatial.distance import cdist
import trimesh

from build_c12a_sphere_model import (
    REPO, cover_lattice, digest, read_json, transform, validate, write_json, write_model,
)
from preview_c12a_sphere_model import preview


def minimal_signatures(signatures: set[int]) -> list[int]:
    """A covering constraint on a subset implies one on any superset."""
    if not signatures or any(mask <= 0 for mask in signatures):
        raise ValueError("candidate spheres do not cover the complete lattice")
    rows = []
    # Each retained row is indexed by one of its set bits. Any future superset
    # contains that bit, so only the buckets named by the new mask need testing.
    buckets: dict[int, list[int]] = {}
    singleton_bits = 0
    for mask in sorted(signatures, key=lambda s: (s.bit_count(), s)):
        if mask & singleton_bits:
            continue
        bits = []
        remaining = mask
        redundant = False
        while remaining:
            bit = remaining & -remaining
            remaining -= bit
            bits.append(bit)
            if any(small & mask == small for small in buckets.get(bit, ())):
                redundant = True
                break
        if redundant:
            continue
        rows.append(mask)
        if len(bits) == 1:
            singleton_bits |= mask
        else:
            anchor = min(bits, key=lambda bit: len(buckets.get(bit, ())))
            buckets.setdefault(anchor, []).append(mask)
    return rows


def select_spheres(signatures: set[int], count: int, seconds: float) -> tuple[list[int], dict]:
    if count < 1 or any(mask < 0 or mask >> count for mask in signatures):
        raise ValueError("invalid candidate signature")
    rows = minimal_signatures(signatures)
    columns = []
    row_offsets = [0]
    for mask in rows:
        while mask:
            bit = mask & -mask
            columns.append(bit.bit_length() - 1)
            mask -= bit
        row_offsets.append(len(columns))
    matrix = csr_matrix((np.ones(len(columns)), columns, row_offsets), shape=(len(rows), count))
    # Keep a feasible greedy incumbent independently of MILP termination status.
    remaining = np.ones(len(rows), dtype=bool)
    column_matrix = matrix.tocsc()
    scores = np.diff(column_matrix.indptr).astype(np.int64)
    mandatory = {mask.bit_length() - 1 for mask in rows if mask.bit_count() == 1}
    greedy = sorted(mandatory)

    def cover_column(column):
        candidates = column_matrix.indices[column_matrix.indptr[column]:column_matrix.indptr[column + 1]]
        fresh = candidates[remaining[candidates]]
        remaining[fresh] = False
        for row in fresh:
            neighbors = matrix.indices[matrix.indptr[row]:matrix.indptr[row + 1]]
            scores[neighbors] -= 1

    for column in greedy:
        cover_column(column)
    queue = [(-int(scores[i]), i) for i in range(count) if i not in mandatory and scores[i] > 0]
    heapq.heapify(queue)
    while remaining.any():
        if not queue:
            raise ValueError("remaining cover constraints have no candidate")
        old_score, chosen = heapq.heappop(queue)
        if -old_score != scores[chosen]:
            if scores[chosen] > 0:
                heapq.heappush(queue, (-int(scores[chosen]), chosen))
            continue
        greedy.append(chosen)
        cover_column(chosen)
    cover_counts = np.asarray(matrix[:, greedy].sum(axis=1)).ravel()
    for i in greedy.copy()[::-1]:
        if i in mandatory:
            continue
        covered_rows = column_matrix.indices[column_matrix.indptr[i]:column_matrix.indptr[i + 1]]
        if np.all(cover_counts[covered_rows] > 1):
            greedy.remove(i)
            cover_counts[covered_rows] -= 1
    result = milp(np.ones(count), integrality=np.ones(count), bounds=Bounds(0, 1),
                  constraints=LinearConstraint(matrix, 1, np.inf),
                  options={"time_limit": seconds, "mip_rel_gap": 0.0})
    selected = sorted(greedy)
    if result.x is not None and np.max(np.abs(result.x - np.rint(result.x))) < 1e-6:
        proposal = np.flatnonzero(result.x > .5).tolist()
        if len(proposal) <= len(selected) and np.all(np.asarray(matrix[:, proposal].sum(axis=1)).ravel() >= 1):
            selected = proposal
    selected_mask = sum(1 << i for i in selected)
    if not all(mask & selected_mask for mask in signatures):
        raise ValueError("selected spheres fail the original signature set")
    dual = getattr(result, "mip_dual_bound", None)
    lower = max(1, len(mandatory), math.ceil(float(dual) - 1e-7)) if dual is not None and math.isfinite(dual) else max(1, len(mandatory))
    if lower > len(selected):
        raise ValueError("solver bound exceeds the independently checked feasible cover")
    return selected, {"signature_count": len(signatures), "minimal_constraint_count": len(rows),
                      "lower_bound": lower, "upper_bound": len(selected),
                      "fixed_candidate_grid_optimal": lower == len(selected),
                      "solver_status": int(result.status), "solver_message": result.message}


def reduce_model(model: dict, spacing: float, seconds: float, max_points: int) -> dict:
    reduced = copy.deepcopy(model)
    reports = []
    new_id = 0
    for body in reduced["bodies"]:
        begin = time.perf_counter()
        original = body["spheres"]
        balls = np.array([[*s["center_m"], s["radius_m"]] for s in original])
        signatures: set[int] = set()
        checked = 0
        for piece in body["pieces"]:
            if digest(REPO / piece["path"]) != piece["sha256"]:
                raise ValueError("stale source mesh")
            mesh = trimesh.load_mesh(REPO / piece["path"], process=True)
            chunks, lattice = cover_lattice(mesh, spacing, max_points)
            for points in chunks:
                points = transform(points, np.asarray(piece["T_body_mesh"]))
                covers = cdist(points, balls[:, :3]) <= balls[None, :, 3] - lattice["half_diagonal_m"]
                packed = np.packbits(covers, axis=1, bitorder="little")
                unique = np.unique(packed.view(np.dtype((np.void, packed.shape[1]))).ravel())
                signatures.update(int.from_bytes(row.tobytes(), "little") for row in unique)
                checked += len(points)
        selected, report = select_spheres(signatures, len(original), seconds)
        body["spheres"] = [original[i] for i in selected]
        source_ids = [s["id"] for s in body["spheres"]]
        for ball in body["spheres"]:
            ball["reduction_input_id"] = ball["id"]
            ball["id"] = new_id
            new_id += 1
        for piece in body["pieces"]:
            piece["selected_ball_count"] = sum(s["source_piece"] == piece["path"] for s in body["spheres"])
        report.update({"body": body["id"], "input_count": len(original), "output_count": len(selected),
                       "retained_input_ids": source_ids, "checked_lattice_points": checked,
                       "seconds": time.perf_counter() - begin})
        reports.append(report)
        print(f"{body['id']}: {len(original)} -> {len(selected)}; "
              f"{checked:,} lattice points; {report['seconds']:.1f}s", flush=True)
    reduced["sphere_count"] = new_id
    reduced["coverage"].update({"basis": "per-link subset cover of convex-piece volume lattices",
                                "spacing_m": spacing})
    reduced["reduction"] = {"method": "per_link_binary_set_cover_subset_only",
        "input_sphere_count": model["sphere_count"], "output_sphere_count": new_id,
        "centers_and_radii_unchanged": True, "coverage_spacing_m": spacing,
        "maximum_bounding_lattice_points_per_piece": max_points,
        "solver": "SciPy milp / HiGHS", "scipy_version": scipy.__version__,
        "solver_seconds_per_link": seconds,
        "optimality_scope": "fixed input spheres and the sufficient convex-volume lattice constraints only",
        "bodies": reports}
    return reduced


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True,
                        help="uncapped candidate model for the legacy subset-reduction workflow")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--spacing", type=float, default=.001)
    parser.add_argument("--solver-seconds", type=float, default=20)
    parser.add_argument("--max-lattice-points", type=int, default=12_000_000)
    args = parser.parse_args()
    if not math.isfinite(args.spacing) or args.spacing <= 0 or \
            not math.isfinite(args.solver_seconds) or args.solver_seconds <= 0:
        parser.error("spacing and solve budget must be finite and positive")
    source_hash = digest(args.model)
    model = read_json(args.model)
    if "reduction" in model:
        parser.error("rebuild the ASD candidate asset first, then reduce it")
    reduced = reduce_model(model, args.spacing, args.solver_seconds, args.max_lattice_points)
    if digest(args.model) != source_hash:
        raise ValueError("source model changed during reduction")
    reduced["reduction"]["input_model_sha256"] = source_hash
    stage = REPO / "build-deps/c12a-spheres/reduction-check"
    write_model(reduced, stage)
    report = validate(stage / "model.json")
    # Publish only after checking the serialized, reduced candidate. The source
    # model is the provenance-recorded ASD candidate pool, not a runtime scene.
    write_model(reduced, args.output)
    write_json(args.output / "validation.json", report)
    write_json(args.output / "reduction.json", reduced["reduction"])
    previous_fk = args.model.parent / "mora_frame_validation.json"
    if previous_fk.exists():
        frames = read_json(previous_fk)
        if frames["model_sha256"] == reduced["reduction"]["input_model_sha256"]:
            frames.update({"fk_evidence_model_sha256": frames["model_sha256"],
                           "model_sha256": digest(args.output / "model.json"),
                           "arm_urdf_sha256": reduced["arm_urdf_sha256"],
                           "reused_after_sphere_subset_only": True})
            write_json(args.output / "mora_frame_validation.json", frames)
    preview(args.output / "model.json", args.output / "preview.html")
    print(f"PASS: {model['sphere_count']} -> {reduced['sphere_count']} spheres; "
          f"{report['checked_lattice_points']:,} rechecked lattice points", flush=True)


if __name__ == "__main__":
    main()
