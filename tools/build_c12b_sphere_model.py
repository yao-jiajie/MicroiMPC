#!/usr/bin/env python3
"""Fit a covered C12B sphere proxy using the existing external ASD pipeline.

The outward budgets apply to the declared virtual convex proxy, not to unknown
factory CAD. Candidate generation/selection and full-volume checking reuse the
C12A offline algorithms; no geometry fitting runs in the control loop.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[name] = "1"

from build_c12a_sphere_budget import fit_body, dense_refinement, holdout_audit
from build_c12a_sphere_precision import (ASD_DEFAULT, REPO, audit_precision, check_body, digest,
    inventory, read_json, select_spheres, validate_precision, write_json, write_model)
from preview_c12a_sphere_model import preview


def worker(path):
    request = read_json(path)
    cache = path.parent
    result = cache / "completed.json"
    if result.exists():
        saved = read_json(result)
        if saved["request"] != request:
            raise ValueError("C12B worker cache identity differs")
        check_body(saved["body"], request["settings"])
        return
    sys.path.insert(0, str(ASD_DEFAULT))
    from ball_decompose.solver import _load_native
    native = _load_native()
    args = SimpleNamespace(cache=cache, grid_cache=Path(request["grid_cache"]),
        grid_spacing=request["grid_spacing_m"], candidate_stride=3,
        maximum=request["outward_budget_m"], solver_seconds=45., threads=4)
    body, report = fit_body(request["body"], args, native)
    body, report = dense_refinement(body, report, args, native)
    _, signatures = check_body(body, request["settings"], signatures=True)
    keep, selection = select_spheres(signatures, len(body["spheres"]), 8.)
    selection["fixed_box_subset_optimal"] = selection.pop("fixed_candidate_grid_optimal")
    body["spheres"] = [body["spheres"][index] for index in keep]
    check_body(body, request["settings"])
    report["verified_subset"] = selection
    report["sphere_count"] = len(keep)
    write_json(result, {"request": request, "body": body, "report": report})
    print(f"PASS {body['id']}: {len(keep)} spheres", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=REPO / "assets/machine_c12b_virtual")
    parser.add_argument("--cache", type=Path, default=REPO / "build-deps/c12b-hardware/spheres")
    parser.add_argument("--output", type=Path, default=REPO / "assets/sphere_models/c12b_proxy_10mm")
    parser.add_argument("--workers", type=int, choices=(1, 2), default=2)
    parser.add_argument("--worker-request", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.worker_request:
        worker(args.worker_request.resolve())
        return
    if args.output.exists():
        raise ValueError("choose a new output directory; existing assets are not overwritten")
    bodies, urdf, scene = inventory(args.scene.resolve())
    import xml.etree.ElementTree as ET
    if ET.parse(urdf).getroot().attrib["name"] != "Agilebot_GBT_C12B":
        raise ValueError("C12B scene required")
    sys.path.insert(0, str(ASD_DEFAULT))
    from methods.method_01_spheres.runner import runtime_info, source_info
    settings = {"method": "source_convex_outward_budget_then_adaptive_cover", "maximum_outward_m": .010,
        "maximum_outward_by_body_m": {body["id"]: .010 for body in bodies},
        "numeric_reserve_m": 1e-6, "minimum_extent_m": .000025, "maximum_boxes_per_piece": 2_000_000,
        "witness_reserve_m": .0001, "integer_coordinate_unit_m": 1e-6, "candidate_stride": 3,
        "sphere_centers": "external ASD grid candidates; continuous-source radii before native set cover"}
    identity = {"builder_sha256": digest(Path(__file__)),
        "candidate_tool_sha256": digest(REPO / "tools/build_c12a_sphere_budget.py"),
        "coverage_tool_sha256": digest(REPO / "tools/build_c12a_sphere_precision.py"),
        "asd": {"source": source_info(), "runtime": runtime_info()}}
    paths = []
    for body in bodies:
        path = args.cache.resolve() / body["id"] / "request.json"
        request = {"body": body, "settings": settings, "generation": identity,
            "outward_budget_m": settings["maximum_outward_by_body_m"][body["id"]],
            "grid_spacing_m": .002, "grid_cache": str(args.cache.resolve() / "grids_2mm")}
        if path.exists() and read_json(path) != request:
            raise ValueError(f"C12B worker identity changed: {path}")
        write_json(path, request)
        paths.append(path)

    def run(path):
        print("START", path.parent.name, flush=True)
        with (path.parent / "worker.log").open("a") as log:
            subprocess.run([sys.executable, "-u", str(Path(__file__).resolve()), "--worker-request", str(path)],
                           cwd=REPO, stdout=log, stderr=subprocess.STDOUT, check=True)
        print("DONE", path.parent.name, flush=True)
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        list(pool.map(run, paths))
    fitted, reports = [], []
    total = 0
    for path in paths:
        row = read_json(path.parent / "completed.json")
        body = copy.deepcopy(row["body"])
        for sphere in body["spheres"]:
            sphere["id"] = total
            total += 1
        fitted.append(body)
        reports.append(row["report"])
    model = {"format": "microi_mpc.offline_sphere_model.v1", "robot": "Agilebot_GBT_C12B",
        "sphere_urdf": "c12b_spheres.urdf", "units": {"length": "m", "joint": "rad"},
        "purpose": "C12B virtual convex-proxy approximation; not a product default",
        "coordinate_convention": "sphere centers in named link frames; URDF joint coordinates",
        "reference_geometry": "C12B web-visual convex proxy; factory CAD equivalence unverified",
        "scope": "bare arm including base; mounted tools excluded; physical geometry not validated",
        "physical_geometry_validated": False, "scene": scene, "arm_urdf": urdf.relative_to(REPO).as_posix(),
        "arm_urdf_sha256": digest(urdf), "asd": identity["asd"], "generation": identity,
        "parameters": {"spacing_m": .006, "outward_m": .010, "inward_m": 0.},
        "precision_cover": settings, "bodies": fitted, "sphere_count": total,
        "coverage": {"numerical_volume_cover_checked": True, "formal_interval_certificate": False,
                     "basis": "continuous-source radii and full-volume adaptive convex-box checks"},
        "selection": {"bodies": reports, "input_sphere_count": sum(r["candidate_count"] for r in reports), "output_sphere_count": total}}
    stage = args.cache.resolve() / "export-check"
    write_model(model, stage)
    validation = validate_precision(stage / "model.json")
    write_json(stage / "validation.json", validation)
    geometry = audit_precision(stage / "model.json")
    holdout = holdout_audit(model)
    args.output.mkdir(parents=True)
    write_model(model, args.output)
    write_json(args.output / "validation.json", validation)
    write_json(args.output / "geometry_error.json", geometry)
    write_json(args.output / "holdout.json", {"model_sha256": digest(args.output / "model.json"), **holdout})
    preview(args.output / "model.json", args.output / "preview.html")
    print(f"PASS C12B {total} spheres; complete declared-proxy coverage; factory shape error remains unverified", flush=True)


if __name__ == "__main__":
    main()
