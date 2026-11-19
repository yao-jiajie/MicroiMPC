#!/usr/bin/env python3
"""Bind a verified offline robot sphere asset to an unchanged static field.

Field coefficients and their original geometry audit keep their identities.
New robot query points, numerical checks and runtime reports use a separate
directory. No robot transport or product configuration is changed.
"""
from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
import subprocess

import numpy as np

from build_c12a_sphere_model import REPO, read_json, transform, write_json
from build_environment_bspline import ASSET, CACHE, EXTERNAL, NATIVE, endpoint_literals, example_safe_distance, external_module, sha
from preview_c12a_sphere_model import link_poses
from geometry_example_identity import verify_example_inputs

BOUND_ASSET = REPO / "assets/environment_fields" / f"c12a_per_link_{example_safe_distance()*1000:g}mm"
MODEL = REPO / "assets/sphere_models/c12a_10mm/model.json"
CURRENT_FIELD_ASSET = REPO / "assets/environment_fields/c12a_expanded"


def verify_robot_scene(model: dict, original: dict) -> dict:
    """Allow a robot replacement only with the identical static snapshot."""
    scene = model["scene"]
    path = REPO / scene["scene"]
    if sha(path) != scene["scene_sha256"]:
        raise ValueError("robot scene changed")
    if scene["scene"] == original["scene"]:
        if scene["scene_sha256"] != original["scene_sha256"]:
            raise ValueError("field source scene changed")
        return scene
    source = read_json(REPO / original["scene"])
    replacement = read_json(path)
    proof = read_json(path.parent / "binding_source.json")
    if (proof.get("static_geometry_unchanged") is not True or
            proof["source_scene_sha256"] != original["scene_sha256"] or
            proof["scene_sha256"] != scene["scene_sha256"] or
            proof["robot_urdf_sha256"] != model["arm_urdf_sha256"]):
        raise ValueError("robot replacement requires a checked static scene binding")
    expected = {Path(item["urdf"]).parent.name.removeprefix("device_") for item in original["objects"]}
    def snapshot(config, folder):
        arms = {arm["id"] for arm in config["devices"]["robot_arm"]}
        rows = {}
        for category, entries in config["devices"].items():
            if category in ("robot_arm", "modbus"):
                continue
            for dev in entries:
                if dev.get("is_enabled", 0) == 1 or dev.get("mount", {}).get("parent_assembly_device_id") in arms:
                    continue
                file = dev.get("file_property", {}).get("path", "")
                if not file:
                    continue
                if dev["id"] in rows:
                    raise ValueError("duplicate static device identity")
                urdf = folder / ("device_" + dev["id"]) / file.lstrip("/")
                rows[dev["id"]] = {"urdf": str(urdf.resolve()), "sha256": sha(urdf),
                    "pose": dev.get("parameters", {}).get("coord_design_transformation", [0] * 6),
                    "name": dev.get("name", "")}
        return rows
    before = snapshot(source, (REPO / original["scene"]).parent)
    after = snapshot(replacement, path.parent)
    if set(before) != expected or before != after or set(proof["static_device_ids"]) != expected:
        raise ValueError("robot replacement changed static geometry or poses; rebuild the field")
    return scene


def check_domain(points: np.ndarray, manifest: dict) -> float:
    lower, upper = np.asarray(manifest["query_lower_m"]), np.asarray(manifest["query_upper_m"])
    margin = np.minimum(points-lower, upper-points)
    if not np.isfinite(points).all() or np.any(margin < 0):
        raise ValueError("new sphere centers exceed the declared field query domain; rebuild or enlarge the field")
    # Also verify that every cubic query has its complete four-control support.
    from build_environment_bspline import control_box
    first, end = control_box(lower, upper, manifest["resolution_m"])
    support = np.floor(points/manifest["resolution_m"]-.5).astype(np.int64)-1
    if np.any(support < first) or np.any(support+3 >= end):
        raise ValueError("new query lacks complete cubic support")
    return float(margin.min())


def verify_field(field_asset: Path) -> dict:
    manifest = read_json(field_asset/"manifest.json")
    geometry = read_json(field_asset/"geometry_error.json")
    if not geometry["passed"] or geometry["source_manifest_sha256"] != sha(field_asset/"manifest.json"):
        raise ValueError("field geometry audit does not match its original manifest")
    for key in ("field_metadata_sha256", "control_data_sha256", "query_lower_m", "query_upper_m"):
        if geometry[key] != manifest[key]:
            raise ValueError(f"field geometry audit changed: {key}")
    directory = REPO/manifest["cache_directory"]
    paths = [(directory/"controls.float64.bin", manifest["control_data_sha256"]),
             (directory/"field.json", manifest["field_metadata_sha256"]),
             (directory/"geometry.json", manifest["geometry_sha256"]),
             (REPO/manifest["scene"], manifest["scene_sha256"]),
             (REPO/"src/collision/scene_loader.cpp", manifest["scene_loader_source_sha256"])]
    for item in manifest["objects"]:
        paths.extend([(REPO/item["mesh"], item["mesh_sha256"]), (REPO/item["urdf"], item["urdf_sha256"])])
    paths.extend((EXTERNAL/name, digest) for name, digest in manifest["external_source_hashes"].items())
    for path, digest in set(paths):
        if sha(path) != digest:
            raise ValueError(f"field source or coefficients changed: {path}")
    return manifest


def verify_binding(asset: Path = BOUND_ASSET) -> dict:
    manifest = read_json(asset/"manifest.json")
    field_path = REPO/manifest["field_asset_manifest"]
    if sha(field_path) != manifest["field_asset_manifest_sha256"]:
        raise ValueError("binding references a changed original field manifest")
    original = verify_field(field_path.parent)
    # Robot/query identities may differ; the field geometry and support may not.
    for key in ("geometry_sha256", "control_data_sha256", "field_metadata_sha256", "objects",
                "cache_directory", "query_lower_m", "query_upper_m", "resolution_m", "cap_m"):
        if manifest[key] != original[key]:
            raise ValueError(f"binding changed the field identity: {key}")
    if sha(REPO/manifest["field_geometry_audit"]) != manifest["field_geometry_audit_sha256"]:
        raise ValueError("original field geometry audit changed")
    model_path = REPO/manifest["sphere_model"]
    model = read_json(model_path)
    scene = verify_robot_scene(model, original)
    if manifest["scene"] != scene["scene"] or manifest["scene_sha256"] != scene["scene_sha256"]:
        raise ValueError("robot binding scene differs from its sphere model")
    query_dir = REPO/manifest["query_cache_directory"]
    checks = [(model_path, manifest["sphere_model_sha256"]),
              (REPO/model["arm_urdf"], model["arm_urdf_sha256"]),
              (model_path.parent/"validation.json", manifest["sphere_validation_sha256"]),
              (query_dir/"query_points.float64.bin", manifest["query_data_sha256"]),
              (query_dir/"q_states.json", manifest["q_states_sha256"])]
    for path, digest in checks:
        if sha(path) != digest:
            raise ValueError(f"binding input changed: {path}")
    # source_example_sha256 identifies the historical complete example. The
    # field binding depends on these geometry inputs, not sender gate/budget
    # settings. Keep all robot, scene, coefficient and audit hashes strict.
    verify_example_inputs(REPO/"example/python/realtime.py", manifest)
    validation = read_json(asset/"binding_validation.json")
    if not validation["passed"] or validation["source_manifest_sha256"] != sha(asset/"manifest.json"):
        raise ValueError("rerun numerical binding validation before comparing")
    if sha(NATIVE/"bspline_point_probe") != validation["native_probe_sha256"] or \
            sha(query_dir/"samples.float64.bin") != validation["samples_sha256"]:
        raise ValueError("binding point-query executable or samples changed")
    return manifest


def bind(model_path: Path, field_asset: Path, asset: Path) -> dict:
    if asset.resolve() == field_asset.resolve():
        raise ValueError("the robot binding must use a different directory from the original field asset")
    original = verify_field(field_asset)
    model = read_json(model_path)
    scene = verify_robot_scene(model, original)
    validation = read_json(model_path.parent/"validation.json")
    if not validation["passed"] or validation["model_sha256"] != sha(model_path) or \
            sha(REPO/model["arm_urdf"]) != model["arm_urdf_sha256"]:
        raise ValueError("sphere asset requires matching exported-model validation")
    if model["units"] != {"length": "m", "joint": "rad"}:
        raise ValueError("sphere binding requires SI units")
    bodies = {body["id"]: body for body in model["bodies"]}
    if len(bodies) != 7 or set(bodies) != {"base_link", *(f"link{i}" for i in range(1, 7))}:
        raise ValueError("this offline experiment requires a bare six-axis C12 arm plus fixed base")
    count = sum(len(body["spheres"]) for body in model["bodies"])
    if count != model["sphere_count"]:
        raise ValueError("sphere inventory mismatch")
    start, goal = endpoint_literals()
    safe = example_safe_distance()
    q_states = np.linspace(start, goal, 65)
    points = []
    for q in q_states:
        frames = link_poses(REPO/model["arm_urdf"], q.tolist())
        points.append(np.vstack([transform([s["center_m"] for s in body["spheres"]], frames[body["id"]])
                                 for body in model["bodies"]]))
    points = np.concatenate(points)
    domain_margin = check_domain(points, original)
    radii = np.asarray([s["radius_m"] for b in model["bodies"] for s in b["spheres"]])
    if not np.isfinite(radii).all() or np.any(radii <= 0):
        raise ValueError("invalid sphere radius")
    rng = np.random.default_rng(20261103)
    lower, upper = np.asarray(original["query_lower_m"]), np.asarray(original["query_upper_m"])
    random = lower+.004+rng.random((4096, 3))*(upper-lower-.008)
    base, epsilon = random[:128], 1e-6
    differences = np.concatenate([base+sign*epsilon*np.eye(3)[axis] for axis in range(3) for sign in (1, -1)])
    all_points = np.vstack([points, random, differences])
    check_domain(all_points, original)
    query_dir = CACHE/"bindings"/sha(model_path)[:20]/f"safe_{safe*1000:g}mm"
    query_dir.mkdir(parents=True, exist_ok=True)
    asset.mkdir(parents=True, exist_ok=True)
    all_points.astype("<f8").tofile(query_dir/"query_points.float64.bin")
    write_json(query_dir/"q_states.json", {"q_rad": q_states.tolist(),
        "scope": "synthetic domain/FK queries, not an executable MIR or MPC trajectory"})
    manifest = copy.deepcopy(original)
    manifest.update(scene)
    manifest.update({"format": "microi_mpc.offline_sphere_field_binding.v1",
        "scope": "independent offline sphere/field experiment; product defaults unchanged",
        "field_asset_manifest": (field_asset/"manifest.json").relative_to(REPO).as_posix(),
        "field_asset_manifest_sha256": sha(field_asset/"manifest.json"),
        "field_geometry_audit": (field_asset/"geometry_error.json").relative_to(REPO).as_posix(),
        "field_geometry_audit_sha256": sha(field_asset/"geometry_error.json"),
        "sphere_model": model_path.relative_to(REPO).as_posix(), "sphere_model_sha256": sha(model_path),
        "sphere_validation_sha256": sha(model_path.parent/"validation.json"), "sphere_count": count,
        "fixed_base_spheres": len(bodies["base_link"]["spheres"]),
        "moving_sphere_count": count-len(bodies["base_link"]["spheres"]),
        "safe_distance_m": safe, "start_q_rad": start, "goal_q_rad": goal,
        "source_example_sha256": sha(REPO/"example/python/realtime.py"),
        "query_cache_directory": query_dir.relative_to(REPO).as_posix(),
        "query_points": len(all_points), "sphere_query_points": len(points), "synthetic_q_states": 65,
        "gradient_base_first": len(points), "gradient_base_count": len(base),
        "finite_difference_first": len(points)+len(random), "finite_difference_epsilon_m": epsilon,
        "query_data_sha256": sha(query_dir/"query_points.float64.bin"),
        "q_states_sha256": sha(query_dir/"q_states.json")})
    write_json(asset/"manifest.json", manifest)
    field_dir = REPO/original["cache_directory"]
    request = {"field_metadata": str(field_dir/"field.json"),
        "points_binary": str(query_dir/"query_points.float64.bin"),
        "samples_binary": str(query_dir/"samples.float64.bin"), "timing_json": str(query_dir/"point_timing.json"),
        "sphere_batch": count, "benchmark_point_count": len(points), "repeats": 3}
    write_json(query_dir/"query_request.json", request)
    subprocess.run([str(NATIVE/"bspline_point_probe"), str(query_dir/"query_request.json")], check=True)
    samples = np.fromfile(query_dir/"samples.float64.bin", dtype="<f8").reshape(-1, 4)
    print(f"Checking {len(all_points)} new query points against all declared convex pieces", flush=True)
    module = external_module(EXTERNAL)
    parsed, _, _ = module.geometry(field_dir/"geometry.json")
    import igl
    exact = np.full(len(all_points), np.inf)
    for vertices, faces, planes, _ in parsed:
        distance = igl.signed_distance(all_points, vertices, faces, igl.SIGNED_DISTANCE_TYPE_UNSIGNED)[0]
        inside = np.max(all_points@planes[:, :3].T+planes[:, 3], axis=1) <= 0
        exact = np.minimum(exact, np.where(inside, -distance, distance))
    exact = np.minimum(original["cap_m"], exact)
    error = samples[:, 0]-exact
    first = manifest["finite_difference_first"]
    fd = samples[first:, 0].reshape(3, 2, len(base))
    fd = ((fd[:, 0]-fd[:, 1])/(2*epsilon)).T
    derivative_error = float(np.max(np.abs(fd-samples[len(points):len(points)+len(base), 1:])))
    shift, tolerance = .0001, 1e-5
    required = radii+safe
    extra = np.hypot(required, original["resolution_m"])-required+1e-6
    accepted = samples[:len(points), 0]-np.tile(radii, 65)-safe-shift >= -tolerance
    margins = exact[:len(points)]-np.tile(radii, 65)-safe
    if not accepted.any() or not np.isfinite(samples).all() or np.max(np.abs(error)) > original["resolution_m"]+1e-7 or \
            derivative_error > 5e-6 or extra.max() > shift or required.max()+shift >= original["cap_m"] or \
            margins[accepted].min() < -tolerance:
        raise ValueError("new sphere/field numerical or positive-clearance validation failed")
    outside = lower.copy()
    outside[0] -= 1e-5
    outside.astype("<f8").tofile(query_dir/"outside.float64.bin")
    negative = {**request, "points_binary": str(query_dir/"outside.float64.bin"),
                "samples_binary": str(query_dir/"outside_samples.float64.bin"),
                "timing_json": str(query_dir/"outside_timing.json"),
                "sphere_batch": 1, "benchmark_point_count": 1}
    write_json(query_dir/"outside_request.json", negative)
    rejected = subprocess.run([str(NATIVE/"bspline_point_probe"), str(query_dir/"outside_request.json")],
                              capture_output=True, text=True)
    if rejected.returncode == 0 or "exceeds declared query box" not in rejected.stderr:
        raise ValueError("field query-domain rejection failed")
    report = {"passed": True, "sphere_count": count, "moving_spheres": manifest["moving_sphere_count"],
        "fixed_base_spheres": manifest["fixed_base_spheres"], "query_points": len(all_points),
        "sphere_query_points": len(points), "synthetic_configurations": 65,
        "minimum_synthetic_domain_margin_m": domain_margin,
        "source_manifest_sha256": sha(asset/"manifest.json"), "sphere_model_sha256": sha(model_path),
        "field_coefficients_rebuilt": False, "original_field_manifest_sha256": sha(field_asset/"manifest.json"),
        "field_geometry_audit_reused_for_unchanged_field": manifest["field_geometry_audit"],
        "field_geometry_audit_sha256": manifest["field_geometry_audit_sha256"],
        "maximum_distance_overestimate_m": max(0., float(error.max())),
        "maximum_distance_underestimate_m": max(0., float(-error.min())),
        "maximum_spatial_gradient_component_error": derivative_error,
        "runtime_field_shift_m": shift, "required_safe_distance_m": safe,
        "solver_acceptance_tolerance_m": tolerance, "maximum_ideal_extra_plus_1um_m": float(extra.max()),
        "sampled_accepted_sphere_queries": int(accepted.sum()),
        "minimum_exact_margin_of_sampled_accepted_spheres_m": float(margins[accepted].min()),
        "out_of_domain_rejected": True, "formal_interval_certificate": False,
        "scope": "finite-query binding validation; synthetic states do not establish continuous trajectory safety",
        "native_probe_sha256": sha(NATIVE/"bspline_point_probe"), "samples_sha256": sha(query_dir/"samples.float64.bin"),
        "tool_sha256": sha(Path(__file__)), "point_timing": read_json(query_dir/"point_timing.json")}
    write_json(asset/"binding_validation.json", report)
    print(json.dumps(report, indent=2), flush=True)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument("--field-asset", type=Path, default=CURRENT_FIELD_ASSET)
    parser.add_argument("--output", type=Path, default=BOUND_ASSET)
    args = parser.parse_args()
    bind(args.model.resolve(), args.field_asset.resolve(), args.output.resolve())
