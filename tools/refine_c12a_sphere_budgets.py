#!/usr/bin/env python3
"""Replace selected offline link covers under individual outward budgets.

All centers come from ASD candidate grids. Unchanged link geometry is retained;
new covers pass serialized full-volume and holdout checks before publication.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import copy
import json
import math
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(variable, "1")

from build_c12a_sphere_budget import dense_refinement, fit_body, holdout_audit
from build_c12a_sphere_precision import (
    ASD_DEFAULT, REPO, audit_precision, body_outward_budget, check_body, digest,
    read_json, select_spheres, validate_precision, write_json, write_model,
)
from preview_c12a_sphere_model import preview


def worker(request_path: Path) -> None:
    request = read_json(request_path)
    cache = request_path.parent
    completed = cache / "completed.json"
    if completed.exists():
        saved = read_json(completed)
        if saved["request"] != request:
            raise ValueError("completed link job has a different identity")
        check_body(saved["body"], request["settings"])
        print(f"Reused checked cover: {request['body']['id']}", flush=True)
        return
    sys.path.insert(0, str(ASD_DEFAULT))
    from ball_decompose.solver import _load_native
    from methods.method_01_spheres.runner import runtime_info, source_info
    native = _load_native()
    args = SimpleNamespace(cache=cache, grid_cache=Path(request["grid_cache"]),
        grid_spacing=request.get("grid_spacing_m", .00075),
        maximum=request["maximum"], candidate_stride=request["candidate_stride"],
        solver_seconds=request["solver_seconds"], threads=request["threads"])
    body, report = fit_body(request["body"], args, native)
    body, report = dense_refinement(body, report, args, native)
    _, signatures = check_body(body, request["settings"], signatures=True)
    keep, reduction = select_spheres(signatures, len(body["spheres"]), 8.)
    reduction["fixed_box_subset_optimal"] = reduction.pop("fixed_candidate_grid_optimal")
    before = len(body["spheres"])
    body["spheres"] = [body["spheres"][i] for i in keep]
    check_body(body, request["settings"])
    report["verified_box_subset"] = {**reduction, "input_count": before, "output_count": len(keep)}
    report["sphere_count"] = len(keep)
    report["fit_generation_identity"] = {"request_sha256": digest(request_path),
        "asd": {"source": source_info(), "runtime": runtime_info()}}
    write_json(completed, {"request": request, "body": body, "report": report})
    print(f"PASS {body['id']}: {len(keep)} spheres, outward budget {args.maximum*1000:g} mm", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=REPO/"assets/sphere_models/c12a_10mm/model.json")
    parser.add_argument("--budget", action="append", default=[], metavar="LINK=METERS")
    parser.add_argument("--cache", type=Path, default=REPO/"build-deps/c12a-spheres/per-link")
    parser.add_argument("--grid-cache", type=Path, default=REPO/"build-deps/c12a-spheres/continuous-10mm/grids")
    parser.add_argument("--grid-spacing", type=float, default=.00075)
    parser.add_argument("--candidate-stride", type=int, default=8)
    parser.add_argument("--solver-seconds", type=float, default=60.)
    parser.add_argument("--threads", type=int, choices=(1, 2, 4, 8), default=4)
    parser.add_argument("--workers", type=int, choices=(1, 2), default=2)
    parser.add_argument("--worker-request", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.worker_request:
        worker(args.worker_request.resolve())
        return
    model_path = args.model.resolve()
    source_hash = digest(model_path)
    model = copy.deepcopy(read_json(model_path))
    settings = model["precision_cover"]
    budgets = {b["id"]: body_outward_budget(settings, b["id"]) for b in model["bodies"]}
    for option in args.budget:
        name, value = option.split("=", 1)
        if name not in budgets:
            parser.error(f"unknown link: {name}")
        budgets[name] = float(value)
    if not args.budget or not math.isfinite(args.solver_seconds) or args.solver_seconds <= 0 or not math.isfinite(args.grid_spacing) or args.grid_spacing <= 0 or args.candidate_stride < 1:
        parser.error("explicit link budgets and a positive solver budget are required")
    settings["maximum_outward_by_body_m"] = budgets
    for name in budgets:
        body_outward_budget(settings, name)
    changed = [b["id"] for b in model["bodies"]
               if budgets[b["id"]] != body_outward_budget(read_json(model_path)["precision_cover"], b["id"])]
    if not changed:
        print("The model already has the requested budgets; validating it", flush=True)
        validate_precision(model_path)
        return
    old_selection = {r["body"]: r for r in model["selection"]["bodies"]}
    requests = {}
    for body in model["bodies"]:
        if body["id"] not in changed:
            continue
        directory = args.cache.resolve() / f"{body['id']}_{budgets[body['id']]*1000:g}mm"
        directory.mkdir(parents=True, exist_ok=True)
        request = {"body": body, "maximum": budgets[body["id"]], "settings": settings,
            "candidate_stride": args.candidate_stride, "solver_seconds": args.solver_seconds, "threads": args.threads,
            "grid_spacing_m": args.grid_spacing,
            "grid_cache": str(args.grid_cache.resolve()), "source_model_sha256": source_hash,
            "builder_sha256": digest(Path(__file__)),
            "candidate_builder_sha256": digest(REPO/"tools/build_c12a_sphere_budget.py"),
            "validation_tool_sha256": digest(REPO/"tools/build_c12a_sphere_precision.py")}
        path = directory / "request.json"
        if path.exists() and read_json(path) != request:
            raise ValueError(f"link job identity changed: {path}")
        write_json(path, request)
        requests[body["id"]] = path

    def run(item):
        name, path = item
        print(f"START {name}: outward <= {budgets[name]*1000:g} mm; {path.parent/'worker.log'}", flush=True)
        with (path.parent/"worker.log").open("a") as log:
            subprocess.run([sys.executable, "-u", str(Path(__file__).resolve()), "--worker-request", str(path)],
                cwd=REPO, stdout=log, stderr=subprocess.STDOUT, check=True)
        print(f"DONE {name}", flush=True)
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        list(pool.map(run, requests.items()))
    selections = []
    for index, body in enumerate(model["bodies"]):
        if body["id"] in requests:
            result = read_json(requests[body["id"]].parent/"completed.json")
            model["bodies"][index] = result["body"]
            selections.append(result["report"])
        else:
            selections.append(old_selection[body["id"]])
    next_id = 0
    for body in model["bodies"]:
        for sphere in body["spheres"]:
            sphere["id"] = next_id
            next_id += 1
    model["sphere_count"] = next_id
    model["parameters"]["outward_by_body_m"] = budgets
    model["generation"] = {"method": "retain unchanged link geometry; refit changed link budgets with ASD",
        "tool_sha256": digest(Path(__file__)), "source_model_sha256": source_hash,
        "changed_bodies": changed, "settings": settings,
        "reused_link_geometry": [b["id"] for b in model["bodies"] if b["id"] not in changed]}
    model["selection"] = {"bodies": selections, "input_sphere_count": sum(r["candidate_count"] for r in selections),
        "output_sphere_count": next_id}
    stage = args.cache.resolve()/"export-check"
    write_model(model, stage)
    validation = validate_precision(stage/"model.json")
    write_json(stage/"validation.json", validation)
    geometry = audit_precision(stage/"model.json")
    holdout = {**holdout_audit(model), "model_sha256": digest(stage/"model.json")}
    if digest(model_path) != source_hash:
        raise ValueError("source model changed during fitting")
    write_model(model, model_path.parent)
    for name, value in (("validation", validation), ("geometry_error", geometry), ("holdout", holdout),
                        ("selection", {"model_sha256": digest(model_path), **model["selection"]})):
        write_json(model_path.parent/f"{name}.json", value)
    (model_path.parent/"goal_geometry.json").unlink(missing_ok=True)
    preview(model_path, model_path.parent/"preview.html")
    table = "\n".join(f"| {b['id']} | {len(b['spheres'])} | {budgets[b['id']]*1000:g} |" for b in model["bodies"])
    robot_label = "C12B" if model["robot"] == "Agilebot_GBT_C12B" else "C12A"
    (model_path.parent/"README.md").write_text(
        f"# {robot_label} 本体：逐连杆误差预算球模型\n\n"
        f"MicroiMPC 是关节空间目标跟踪与局部避障库。本目录是 {robot_label} 的独立离线近似资产，包含底座和六个运动连杆，不含挂载工具。\n\n"
        + ("误差相对于声明的网页凸代理；厂家几何等价性及相对真实实体的总外扩尚未验证。\n\n" if robot_label == "C12B" else "") +
        f"当前 **{next_id} 球**，完整实体覆盖的内凹数值上界为 **0 mm**；未作区间算术认证。\n\n"
        "| 连杆 | 球数 | 最大外凸预算 / mm |\n| --- | ---: | ---: |\n"+table+"\n\n"
        f"覆盖复核访问 {validation['visited_boxes']:,} 个空间盒，未决为零；另有 {holdout['probe_count']:,} 个保留探针。\n\n"
        "球心由 ASD 候选网格生成，先限制半径外凸再最小化覆盖球数；其余连杆几何保留。有限预算未证明连续球心空间的全局最少球数。\n\n"
        f"- [主模型](model.json)、[CSV](spheres.csv)、[球 URDF]({model.get('sphere_urdf', 'c12a_spheres.urdf')})、[预览](preview.html)。\n"
        "- [完整覆盖](validation.json)、[逐连杆误差](geometry_error.json)、[独立探针](holdout.json)、[数量选择](selection.json)。\n"
        "- [算法与复现](../../../docs/c12a_sphere_model.md)。\n")
    print(f"PUBLISHED {next_id} spheres; replaced {model_path.parent}", flush=True)


if __name__ == "__main__":
    main()
