#!/usr/bin/env python3
"""Prepare, build and audit a bounded offline C12A environment B-spline asset.

Geometry comes from the existing MORA SceneLoader snapshot. The external method
05 builds signed controls and supplies its unchanged C++ value/gradient kernel.
This tool does not modify the control runtime or publish an online scene graph.
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

from build_c12a_sphere_model import REPO, read_json, transform, write_json
from preview_c12a_sphere_model import link_poses

EXTERNAL = Path("/home/yjj/distance-query-method-comparison")
CACHE = REPO / "build-deps/environment-bspline"
ASSET = REPO / "assets/environment_fields/c12a"
NATIVE = CACHE / "native"


def sha(path: Path) -> str:
    value = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            value.update(chunk)
    return value.hexdigest()


def cubic_weights(t: np.ndarray) -> np.ndarray:
    return np.column_stack(((1-t)**3/6, (3*t**3-6*t*t+4)/6,
                            (-3*t**3+3*t*t+3*t+1)/6, t**3/6))


def control_box(lower: np.ndarray, upper: np.ndarray, h: float) -> tuple[np.ndarray, np.ndarray]:
    return (np.floor(lower/h-.5).astype(np.int64)-1,
            np.floor(upper/h-.5).astype(np.int64)+3)


def external_module(project: Path):
    path = project / "methods/method_05_bspline/signed_field.py"
    spec = importlib.util.spec_from_file_location("external_signed_field", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def endpoint_literals() -> tuple[list, list]:
    root = ast.parse((REPO / "example/python/realtime.py").read_text())
    values = {}
    for node in root.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id in ("START", "GOAL"):
                    values[target.id] = ast.literal_eval(node.value)
    if any(not isinstance(values.get(key), list) or len(values[key]) != 6 for key in ("START", "GOAL")):
        raise ValueError("bounded trial requires explicit six-axis START/GOAL literals in realtime.py")
    return values["START"], values["GOAL"]


def example_safe_distance() -> float:
    """Read the example's explicit SI clearance without importing its SDKs."""
    tree = ast.parse((REPO / "example/python/realtime.py").read_text())
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "SAFE" for t in node.targets):
            value = float(ast.literal_eval(node.value))
            if math.isfinite(value) and value >= 0:
                return value
    raise ValueError("realtime.py must declare a finite nonnegative SAFE in metres")


def prepare(project: Path) -> Path:
    sphere_path = REPO / "assets/sphere_models/c12a/model.json"
    if not sphere_path.is_file():
        raise ValueError("The historical 667-sphere asset was removed. The current per-link sphere asset is in "
                         "assets/sphere_models/c12a_10mm; use expand_environment_bspline.py and "
                         "bind_environment_bspline.py for the current experiment (docs/c12a_sphere_model.md).")
    CACHE.mkdir(parents=True, exist_ok=True)
    ASSET.mkdir(parents=True, exist_ok=True)
    snapshot_path = CACHE / "mora_snapshot.json"
    subprocess.run(["bash", str(REPO / "build-deps/run_microimpc.sh"),
                    str(NATIVE / "export_static_environment"), str(snapshot_path)], check=True, cwd=REPO)
    snapshot = read_json(snapshot_path)
    scene_dir = Path(snapshot["scene_dir"])
    scene_config = scene_dir / "config.json"
    parts, inventory = [], []
    for item in sorted(snapshot["objects"], key=lambda x: x["name"]):
        source = Path(item["path"])
        device_id = item["name"].split("/")[1]
        device = next(d for group in read_json(scene_config)["devices"].values() if isinstance(group, list)
                      for d in group if d.get("id") == device_id)
        urdf = scene_dir / ("device_" + device_id) / device["file_property"]["path"].lstrip("/")
        declared = {(urdf.parent / c.get("filename")).resolve() for c in ET.parse(urdf).findall(".//collision/geometry/convex")}
        if source.resolve() not in declared:
            raise ValueError("MORA snapshot contains a mesh not declared as a convex piece")
        mesh = trimesh.load_mesh(source, process=True)
        if not mesh.is_watertight or mesh.volume <= 0 or not item["collidable"]:
            raise ValueError("field source must be a closed positive-volume collidable convex mesh")
        if len(mesh.vertices) != item["vertices"] or len(mesh.faces) != item["triangles"]:
            raise ValueError("MORA and source STL topology counts differ")
        vertices = transform(mesh.vertices, np.asarray(item["T_world_mesh"]))
        parts.append({"name": item["name"], "vertices_world_m": vertices.tolist(), "triangles": mesh.faces.tolist()})
        inventory.append({"name": item["name"], "mesh": source.relative_to(REPO).as_posix(),
                          "mesh_sha256": sha(source), "urdf": urdf.relative_to(REPO).as_posix(),
                          "urdf_sha256": sha(urdf), "T_world_mesh": item["T_world_mesh"],
                          "vertices": len(mesh.vertices), "triangles": len(mesh.faces)})
    if len(parts) != snapshot["piece_count"] or not parts:
        raise ValueError("incomplete static environment snapshot")
    model = read_json(sphere_path)
    start, goal = endpoint_literals()
    q_states = [(1-a)*np.asarray(start)+a*np.asarray(goal) for a in np.linspace(0, 1, 65)]
    sphere_points = []
    for q in q_states:
        frames = link_poses(REPO / model["arm_urdf"], q.tolist())
        sphere_points.append(np.vstack([transform([s["center_m"] for s in body["spheres"]], frames[body["id"]])
                                        for body in model["bodies"]]))
    sphere_points = np.concatenate(sphere_points)
    lower = np.floor((sphere_points.min(0)-.025)/.01)*.01
    upper = np.ceil((sphere_points.max(0)+.025)/.01)*.01
    h, cap = .002, .2
    first, last = control_box(lower, upper, h)
    count = math.prod(int(x) for x in last-first)
    if count*8 > 2*1024**3:
        raise ValueError("bounded trial control payload exceeds 2 GiB")
    geometry = {"parts": parts}
    identity = {"geometry_sha256": hashlib.sha256(json.dumps(geometry, sort_keys=True).encode()).hexdigest(),
                "sphere_model_sha256": sha(sphere_path), "lower_m": lower.tolist(), "upper_m": upper.tolist(),
                "resolution_m": h, "cap_m": cap, "version": 1}
    key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()[:20]
    directory = CACHE / "fields" / key
    directory.mkdir(parents=True, exist_ok=True)
    write_json(directory / "geometry.json", geometry)
    write_json(directory / "identity.json", identity)
    write_json(directory / "q_states.json", {"q_rad": [q.tolist() for q in q_states],
        "scope": "synthetic geometry-query configurations; not a MIR reference or an executable MPC trajectory"})
    rng = np.random.default_rng(20261029)
    random_points = lower+2*h+rng.random((4096, 3))*(upper-lower-4*h)
    near = []
    for part in parts:
        vertices = np.asarray(part["vertices_world_m"])
        triangles = vertices[np.asarray(part["triangles"])]
        chosen = triangles[rng.integers(0, len(triangles), 128)]
        centers = np.einsum("ni,nij->nj", rng.dirichlet([1, 1, 1], len(chosen)), chosen)
        normals = np.cross(chosen[:, 1]-chosen[:, 0], chosen[:, 2]-chosen[:, 0])
        normals /= np.linalg.norm(normals, axis=1)[:, None]
        for offset in (-4*h, -h, 0, h, 4*h):
            points = centers+offset*normals
            near.append(points[np.all((points > lower+h) & (points < upper-h), axis=1)])
    all_points = np.vstack([sphere_points, random_points, *near])
    gradient_base = random_points[:128]
    epsilon = 1e-6
    fd_first = len(all_points)
    differences = np.concatenate([gradient_base+sign*epsilon*np.eye(3)[axis]
                                  for axis in range(3) for sign in (1, -1)])
    all_points = np.vstack([all_points, differences])
    all_points.astype("<f8").tofile(directory / "query_points.float64.bin")
    request = {"field_directory": str(directory), "geometry_json": str(directory / "geometry.json"),
        "source_geometry_sha256": sha(directory / "geometry.json"), "control_lower": first.tolist(),
        "control_upper_exclusive": last.tolist(), "resolution_m": h, "cap_m": cap, "threads": 8,
        "build_chunk_points": 65536, "max_output_bytes": 2*1024**3}
    write_json(directory / "build_request.json", request)
    files = ["methods/method_05_bspline/signed_field.py", "methods/method_05_bspline/native/query.cpp",
             "methods/method_05_bspline/native/build.cpp", "methods/method_05_bspline/native/bspline.h"]
    manifest = {"format": "microi_mpc.offline_environment_bspline_trial.v1", "scope": "bounded offline trial; not online MPC",
        "scene": scene_config.relative_to(REPO).as_posix(), "scene_sha256": sha(scene_config),
        "static_device_ids": snapshot["static_device_ids"], "static_piece_count": len(parts),
        "triangles": sum(item["triangles"] for item in inventory), "objects": inventory,
        "sphere_model": sphere_path.relative_to(REPO).as_posix(), "sphere_model_sha256": sha(sphere_path),
        "sphere_count": model["sphere_count"], "source_example_sha256": sha(REPO / "example/python/realtime.py"),
        "query_lower_m": lower.tolist(), "query_upper_m": upper.tolist(), "resolution_m": h, "cap_m": cap,
        "control_dimensions": (last-first).tolist(), "control_count": count, "control_bytes": count*8,
        "cache_directory": directory.relative_to(REPO).as_posix(), "geometry_sha256": request["source_geometry_sha256"],
        "query_points": len(all_points), "sphere_query_points": len(sphere_points), "synthetic_q_states": len(q_states),
        "gradient_base_first": len(sphere_points), "gradient_base_count": len(gradient_base),
        "finite_difference_first": fd_first, "finite_difference_epsilon_m": epsilon,
        "external_commit": subprocess.check_output(["git", "-C", str(project), "rev-parse", "HEAD"], text=True).strip(),
        "external_source_hashes": {name: sha(project / name) for name in files},
        "lower_estimate_shift_m": h+1e-6,
        "lower_estimate_scope": "ideal 1-Lipschitz cubic moment bound plus numerical reserve; not an interval certificate"}
    write_json(ASSET / "manifest.json", manifest)
    print(f"Prepared {len(parts)} convex pieces; {count:,} controls; {count*8/1024**3:.3f} GiB; {len(all_points)} queries")
    return directory


def build(project: Path) -> None:
    manifest = read_json(ASSET / "manifest.json")
    directory = REPO / manifest["cache_directory"]
    script = project / "methods/method_05_bspline/signed_field.py"
    if sha(script) != manifest["external_source_hashes"]["methods/method_05_bspline/signed_field.py"]:
        raise ValueError("signed builder changed after preparation")
    if not (directory / "field.unsealed.json").exists():
        environment = os.environ.copy()
        environment.update({"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"})
        subprocess.run([sys.executable, str(script), str(directory / "build_request.json")],
                       check=True, cwd=REPO, env=environment)
    metadata = read_json(directory / "field.unsealed.json")
    if sha(directory / "geometry.json") != manifest["geometry_sha256"] or \
            metadata["source_geometry_sha256"] != manifest["geometry_sha256"] or \
            metadata["control_count"] != manifest["control_count"] or \
            metadata["resolution_m"] != manifest["resolution_m"] or metadata["cap_m"] != manifest["cap_m"]:
        raise ValueError("cached field does not match the prepared geometry and grid")
    if sha(directory / metadata["data_file"]) != metadata["data_sha256"]:
        raise ValueError("coefficient hash mismatch")
    metadata.update({"whole_dataset_field": False, "construction_scope": "bounded_c12a_offline_trial",
                     "query_lower_m": manifest["query_lower_m"], "query_upper_m": manifest["query_upper_m"],
                     "covers_complete_robot_workspace": False})
    write_json(directory / "field.json", metadata)
    manifest["field_metadata_sha256"] = sha(directory / "field.json")
    manifest["control_data_sha256"] = metadata["data_sha256"]
    manifest["native_probe_binary_sha256"] = sha(NATIVE / "bspline_point_probe")
    manifest["mora_exporter_binary_sha256"] = sha(NATIVE / "export_static_environment")
    manifest["scene_loader_source_sha256"] = sha(REPO / "src/collision/scene_loader.cpp")
    manifest["query_data_sha256"] = sha(directory / "query_points.float64.bin")
    manifest["q_states_sha256"] = sha(directory / "q_states.json")
    write_json(ASSET / "manifest.json", manifest)


def validate(project: Path) -> None:
    manifest = read_json(ASSET / "manifest.json")
    directory = REPO / manifest["cache_directory"]
    metadata = read_json(directory / "field.json")
    if sha(directory / "field.json") != manifest["field_metadata_sha256"] or \
            sha(directory / "controls.float64.bin") != manifest["control_data_sha256"]:
        raise ValueError("field identity mismatch")
    if sha(NATIVE / "bspline_point_probe") != manifest["native_probe_binary_sha256"]:
        raise ValueError("probe changed after sealing; rerun build to record its identity")
    if sha(directory / "geometry.json") != manifest["geometry_sha256"] or \
            sha(directory / "query_points.float64.bin") != manifest["query_data_sha256"] or \
            sha(directory / "q_states.json") != manifest["q_states_sha256"]:
        raise ValueError("audit inputs changed after sealing")
    if sha(REPO / manifest["scene"]) != manifest["scene_sha256"] or \
            sha(REPO / "example/python/realtime.py") != manifest["source_example_sha256"] or \
            sha(REPO / "src/collision/scene_loader.cpp") != manifest["scene_loader_source_sha256"] or \
            sha(NATIVE / "export_static_environment") != manifest["mora_exporter_binary_sha256"]:
        raise ValueError("scene or snapshot producer changed; prepare another trial")
    for name, expected in manifest["external_source_hashes"].items():
        if sha(project / name) != expected:
            raise ValueError("external B-spline source changed after preparation")
    if sha(REPO / manifest["sphere_model"]) != manifest["sphere_model_sha256"]:
        raise ValueError("sphere model changed; prepare another trial")
    sphere_model = read_json(REPO / manifest["sphere_model"])
    if sha(REPO / sphere_model["arm_urdf"]) != sphere_model["arm_urdf_sha256"]:
        raise ValueError("robot kinematic chain changed; rebuild the sphere asset")
    for item in manifest["objects"]:
        if sha(REPO / item["mesh"]) != item["mesh_sha256"] or sha(REPO / item["urdf"]) != item["urdf_sha256"]:
            raise ValueError("source geometry changed")
    request = {"field_metadata": str(directory / "field.json"),
        "points_binary": str(directory / "query_points.float64.bin"),
        "samples_binary": str(directory / "samples.float64.bin"),
        "timing_json": str(directory / "timing.json"), "sphere_batch": manifest["sphere_count"],
        "benchmark_point_count": manifest["sphere_query_points"], "repeats": 20}
    write_json(directory / "query_request.json", request)
    subprocess.run([str(NATIVE / "bspline_point_probe"), str(directory / "query_request.json")], check=True)
    outside = np.asarray(manifest["query_lower_m"]).copy()
    outside[0] -= 1e-5
    outside.astype("<f8").tofile(directory / "outside_point.float64.bin")
    negative_request = {**request, "points_binary": str(directory / "outside_point.float64.bin"),
                        "samples_binary": str(directory / "outside_samples.float64.bin"),
                        "timing_json": str(directory / "outside_timing.json"),
                        "sphere_batch": 1, "benchmark_point_count": 1}
    write_json(directory / "outside_request.json", negative_request)
    rejected = subprocess.run([str(NATIVE / "bspline_point_probe"), str(directory / "outside_request.json")],
                              text=True, capture_output=True)
    if rejected.returncode == 0 or "exceeds declared query box" not in rejected.stderr:
        raise ValueError("outside-domain query was not rejected for the expected reason")
    points = np.fromfile(directory / "query_points.float64.bin", dtype="<f8").reshape(-1, 3)
    samples = np.fromfile(directory / "samples.float64.bin", dtype="<f8").reshape(-1, 4)
    module = external_module(project)
    parsed, vertices, faces = module.geometry(directory / "geometry.json")
    # Each separate convex triangle distance is an oracle for the combined-tree
    # control builder and for the spline interpolation at independent locations.
    import igl
    reference = np.full(len(points), np.inf)
    for v, f, planes, _ in parsed:
        unsigned = igl.signed_distance(points, v, f, igl.SIGNED_DISTANCE_TYPE_UNSIGNED)[0]
        inside = np.max(points @ planes[:, :3].T+planes[:, 3], axis=1) <= 0
        reference = np.minimum(reference, np.where(inside, -unsigned, unsigned))
    reference = np.minimum(manifest["cap_m"], reference)
    error = samples[:, 0]-reference
    n, first = manifest["gradient_base_count"], manifest["finite_difference_first"]
    finite = samples[first:first+6*n, 0].reshape(3, 2, n)
    differences = ((finite[:, 0]-finite[:, 1])/(2*manifest["finite_difference_epsilon_m"])).T
    analytic = samples[manifest["gradient_base_first"]:manifest["gradient_base_first"]+n, 1:]
    derivative_error = float(np.max(np.abs(differences-analytic)))
    shifted_error = error-manifest["lower_estimate_shift_m"]
    h = manifest["resolution_m"]
    if not np.isfinite(samples).all() or np.max(np.abs(error)) > h+1e-7 or \
            shifted_error.max() > 1e-7 or derivative_error > 5e-6:
        raise ValueError(f"field audit failed: distance {np.max(np.abs(error))}, derivative {derivative_error}")
    report = {"passed": True, "scope": "bounded offline point-field audit; not a continuous-domain certificate or controller test",
        "static_piece_count": manifest["static_piece_count"], "sphere_count": manifest["sphere_count"],
        "field_metadata_sha256": sha(directory / "field.json"), "control_data_sha256": metadata["data_sha256"],
        "source_manifest_sha256": sha(ASSET / "manifest.json"), "query_points": len(points),
        "reference": "minimum per-convex signed triangle distance, positive cap applied",
        "maximum_distance_overestimate_m": max(0.0, float(error.max())),
        "maximum_distance_underestimate_m": max(0.0, float(-error.min())),
        "maximum_abs_distance_error_m": float(np.abs(error).max()),
        "maximum_shifted_overestimate_m": max(0.0, float(shifted_error.max())),
        "lower_estimate_shift_m": manifest["lower_estimate_shift_m"],
        "finite_difference_points": n, "maximum_gradient_component_error": derivative_error,
        "negative_reference_queries": int((reference < 0).sum()),
        "out_of_domain_query_rejected": True,
        "positive_cap_reference_queries": int((reference >= manifest["cap_m"]).sum()),
        "native_timing": read_json(directory / "timing.json"),
        "field_build_seconds": metadata["builder_elapsed_seconds"],
        "formal_interval_certificate": False, "runtime_integrated": False}
    write_json(ASSET / "validation.json", report)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "build", "validate"))
    parser.add_argument("--distance-project", type=Path, default=EXTERNAL)
    parser.add_argument("--asset-dir", type=Path, default=ASSET)
    args = parser.parse_args()
    ASSET = args.asset_dir.resolve()
    if args.action == "prepare":
        prepare(args.distance_project)
    elif args.action == "build":
        build(args.distance_project)
    else:
        validate(args.distance_project)
