#!/usr/bin/env python3
"""Build an offline C12A sphere asset using an external ASD installation.

This tool orchestrates ASD; it is not part of the motion-control runtime. Each
declared convex piece is processed independently, then its fitted balls receive
a measured lattice-cover padding. Lengths and exported coordinates are in metres.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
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

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.distance import cdist
import trimesh

REPO = Path(__file__).resolve().parents[1]
ASD_DEFAULT = Path("/home/yjj/geometry-simplification-comparison")
SCENE_DEFAULT = REPO / "assets/machine_2042522135246671872"
NUMERICAL_GUARD_M = 1e-8


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_json(path: Path):
    return json.loads(path.read_text())


def write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def pose(xyz=None, rpy=None) -> np.ndarray:
    result = trimesh.transformations.euler_matrix(*(rpy if rpy is not None else [0, 0, 0]), axes="sxyz")
    result[:3, 3] = xyz if xyz is not None else [0, 0, 0]
    return result


def origin(element) -> np.ndarray:
    if element is None:
        return np.eye(4)
    return pose([float(x) for x in element.get("xyz", "0 0 0").split()],
                [float(x) for x in element.get("rpy", "0 0 0").split()])


def transform(points, matrix) -> np.ndarray:
    return np.asarray(points) @ matrix[:3, :3].T + matrix[:3, 3]


def minimum_gap(points: np.ndarray, balls: np.ndarray) -> np.ndarray:
    """Signed point-to-ball-union residual; positive means uncovered."""
    if balls.ndim != 2 or balls.shape[1] != 4 or not len(balls):
        raise ValueError("a nonempty (n,4) ball array is required")
    answer = np.full(len(points), np.inf)
    for first in range(0, len(balls), 128):
        group = balls[first:first + 128]
        distance = cdist(points, group[:, :3])
        answer = np.minimum(answer, np.min(distance - group[None, :, 3], axis=1))
    return answer


def cover_lattice(mesh, spacing: float, max_points: int = 6_000_000):
    """Return streaming chunks of the conservative lattice and its metadata."""
    if not math.isfinite(spacing) or spacing <= 0:
        raise ValueError("spacing must be finite and positive")
    hull = ConvexHull(mesh.vertices)
    planes = hull.equations.copy()
    # Widen each computed plane to contain every source vertex with a guard.
    for first in range(0, len(planes), 128):
        group = planes[first:first + 128]
        excess = np.max(mesh.vertices @ group[:, :3].T + group[:, 3], axis=0)
        group[:, 3] -= np.maximum(0, excess) + NUMERICAL_GUARD_M
    rho = math.sqrt(3) * spacing / 2
    lower = np.floor(mesh.bounds[0] / spacing).astype(np.int64) - 1
    upper = np.ceil(mesh.bounds[1] / spacing).astype(np.int64) + 1
    shape = upper - lower + 1
    count = math.prod(int(x) for x in shape)
    if count > max_points:
        raise ValueError(f"coverage lattice exceeds {max_points:,} points: {count}")
    def chunks():
        for first in range(0, count, 4096):
            indices = np.arange(first, min(count, first + 4096))
            points = (np.column_stack(np.unravel_index(indices, tuple(shape))) + lower) * spacing
            keep = np.ones(len(points), dtype=bool)
            for start in range(0, len(planes), 128):
                group = planes[start:start + 128]
                keep &= np.all(points @ group[:, :3].T + group[:, 3] <= rho + NUMERICAL_GUARD_M, axis=1)
            if keep.any():
                yield points[keep]
    return chunks(), {"half_diagonal_m": rho, "lattice_lower": lower.tolist(),
                      "lattice_upper_inclusive": upper.tolist(), "bounding_lattice_points": count,
                      "reference_hull_volume_m3": float(hull.volume)}


def padded_cover(mesh, balls: np.ndarray, spacing: float, max_points: int = 6_000_000) -> tuple[np.ndarray, dict]:
    """Numerical outer-cover check for the convex hull of the input vertices.

    For any point of the convex reference, its nearest lattice point is within
    rho=sqrt(3)*h/2 and satisfies every expanded face halfspace. Enumerate that
    conservative set G. If e=max_G min_i(||g-c_i||-r_i), increasing every radius
    by max(0,e)+rho covers the reference in exact arithmetic. A separate numeric
    guard is added; this is floating-point validation, not interval arithmetic.
    """
    if balls.ndim != 2 or balls.shape[1] != 4 or not len(balls) or \
            not np.isfinite(balls).all() or np.any(balls[:, 3] <= 0):
        raise ValueError("invalid fitted spheres")
    begin = time.perf_counter()
    chunks, lattice = cover_lattice(mesh, spacing, max_points)
    rho = lattice["half_diagonal_m"]
    maximum = -math.inf
    included = 0
    for points in chunks:
        maximum = max(maximum, float(np.max(minimum_gap(points, balls))))
        included += len(points)
    if not included:
        raise ValueError("coverage lattice is empty")
    padding = max(0.0, maximum) + rho + NUMERICAL_GUARD_M
    padded = balls.copy()
    padded[:, 3] += padding
    # Independent points do not use the ASD grid or the cover-check lattice.
    rng = np.random.default_rng(20261029)
    triangles = mesh.triangles
    selected = triangles[rng.integers(0, len(triangles), 2048)]
    weights = rng.dirichlet([1, 1, 1], len(selected))
    surface = np.einsum("ni,nij->nj", weights, selected)
    inside_vertices = mesh.vertices[rng.integers(0, len(mesh.vertices), (1024, 4))]
    inside_weights = rng.dirichlet([1, 1, 1, 1], len(inside_vertices))
    interior = np.einsum("ni,nij->nj", inside_weights, inside_vertices)
    probes = np.vstack([mesh.vertices, triangles.mean(axis=1), surface, interior])
    maximum_probe_gap = float(np.max(minimum_gap(probes, padded)))
    if maximum_probe_gap > NUMERICAL_GUARD_M:
        raise ValueError(f"padded model leaves independent points uncovered: {maximum_probe_gap}")
    report = {
        "method": "convex_halfspace_lattice_with_uniform_radius_padding",
        "reference": "convex hull of vertices of the declared convex STL",
        "spacing_m": spacing, "lattice_origin_m": [0, 0, 0],
        **lattice, "checked_lattice_points": included,
        "half_diagonal_m": rho, "numeric_guard_m": NUMERICAL_GUARD_M,
        "maximum_raw_grid_gap_m": maximum, "radius_padding_m": padding,
        "independent_probe_count": len(probes), "maximum_padded_probe_gap_m": maximum_probe_gap,
        "maximum_raw_probe_gap_m": float(np.max(minimum_gap(probes, balls))),
        "raw_maximum_source_vertex_gap_m": float(np.max(minimum_gap(mesh.vertices, balls))),
        "source_mesh_volume_m3": float(mesh.volume),
        "numerical_cover_passed": True,
        "formal_interval_certificate": False,
        "outward_error_certified": False,
        "seconds": time.perf_counter() - begin,
    }
    return padded, report


def inventory(scene: Path) -> tuple[list[dict], Path, dict]:
    config = read_json(scene / "config.json")
    arms = config["devices"]["robot_arm"]
    if len(arms) != 1:
        raise ValueError("this offline asset builder requires one bare six-axis arm")
    arm = arms[0]
    arm_urdf = scene / ("device_" + arm["id"]) / arm["file_property"]["path"].lstrip("/")
    arm_xml = ET.parse(arm_urdf).getroot()
    if arm_xml.get("name") not in ("Agilebot_GBT_C12A", "Agilebot_GBT_C12B"):
        raise ValueError("input robot must be the supported Agilebot C12A or C12B model")
    bodies = []
    for link in arm_xml.findall("link"):
        pieces = []
        for collision in link.findall("collision"):
            geometry = collision.find("geometry")
            if geometry is None:
                continue
            for element in geometry.findall("convex"):
                scale = [float(x) for x in element.get("scale", "1 1 1").split()]
                if scale != [1.0, 1.0, 1.0]:
                    raise ValueError("scaled convex inputs require an explicit baked-mesh export")
                source = (arm_urdf.parent / element.attrib["filename"]).resolve()
                pieces.append({"path": source.relative_to(REPO).as_posix(), "sha256": digest(source),
                               "T_body_mesh": origin(collision.find("origin")).tolist()})
        if pieces:
            bodies.append({"id": link.attrib["name"], "kind": "arm", "source_link": link.attrib["name"],
                           "device_id": arm["id"], "device_name": arm.get("name", ""),
                           "urdf": arm_urdf.relative_to(REPO).as_posix(), "urdf_sha256": digest(arm_urdf),
                           "pieces": pieces})
    if [b["id"] for b in bodies if b["kind"] == "arm"] != ["base_link"] + [f"link{i}" for i in range(1, 7)]:
        raise ValueError("the model must contain all seven collision links")
    return bodies, arm_urdf, {"scene": (scene / "config.json").relative_to(REPO).as_posix(),
                              "scene_sha256": digest(scene / "config.json")}


def worker(args) -> None:
    resource.setrlimit(resource.RLIMIT_AS, (6 * 1024**3, 6 * 1024**3))
    job = read_json(args.job)
    sys.path.insert(0, str(args.asd_project))
    from methods.method_01_spheres.runner import run_one
    source = REPO / job["source"]["path"]
    if digest(source) != job["source"]["sha256"]:
        raise ValueError("stale source mesh")
    report = run_one(source, args.directory / "asd", spacing=job["spacing_m"],
                     outward=job["outward_m"], inward=0, time_limit=job["solver_seconds"],
                     backend="cpsat", max_cells=6_000_000)
    raw = read_json(args.directory / "asd/result.json")
    balls = np.asarray([list(b["center_m"]) + [b["radius_m"]] for b in raw["balls"]])
    mesh = trimesh.load_mesh(source, process=True)
    padded, coverage = padded_cover(mesh, balls, job["spacing_m"])
    if digest(source) != job["source"]["sha256"]:
        raise ValueError("source mesh changed during decomposition")
    write_json(args.directory / "piece.json", {"job": job, "asd": report,
               "raw_balls_m": balls.tolist(), "padded_balls_m": padded.tolist(), "coverage": coverage})


def exported_urdf(model, source: Path, destination: Path) -> None:
    root = ET.parse(source).getroot()
    root.set("name", model["robot"] + "_offline_spheres")
    for mesh in root.findall(".//visual/geometry/mesh"):
        mesh.set("filename", os.path.relpath(source.parent / mesh.attrib["filename"], destination.parent))
    links = {link.attrib["name"]: link for link in root.findall("link")}
    for body in model["bodies"]:
        link = links[body["id"]]
        for collision in list(link.findall("collision")):
            link.remove(collision)
        for index, ball in enumerate(body["spheres"]):
            collision = ET.SubElement(link, "collision", name=f"offline_sphere_{index}")
            ET.SubElement(collision, "origin", xyz=" ".join(map(str, ball["center_m"])), rpy="0 0 0")
            ET.SubElement(ET.SubElement(collision, "geometry"), "sphere", radius=str(ball["radius_m"]))
    ET.indent(root)
    ET.ElementTree(root).write(destination, encoding="utf-8", xml_declaration=True)


def build(args) -> None:
    bodies, urdf, scene = inventory(args.scene.resolve())
    args.cache.mkdir(parents=True, exist_ok=True)
    args.output.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(args.asd_project))
    from methods.method_01_spheres.runner import runtime_info, source_info
    provenance = {"source": source_info(), "runtime": runtime_info()}
    jobs = {}
    for body in bodies:
        for piece in body["pieces"]:
            job = {"source": {k: piece[k] for k in ("path", "sha256")}, "spacing_m": args.spacing,
                   "outward_m": args.outward, "inward_m": 0.0, "solver_seconds": args.solver_seconds,
                   "asd_commit": provenance["source"]["commit"],
                   "native_sha256": provenance["runtime"]["native_binary_sha256"], "version": 1}
            key = hashlib.sha256(json.dumps(job, sort_keys=True).encode()).hexdigest()[:20]
            piece["job_key"] = key
            jobs[key] = job
    print(f"Inventory: {len(bodies)} bodies, {sum(len(b['pieces']) for b in bodies)} declared pieces, "
          f"{len(jobs)} unique jobs", flush=True)
    environment = os.environ.copy()
    environment.update({"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"})

    def run(key, job):
        directory = args.cache / key
        directory.mkdir(parents=True, exist_ok=True)
        ready = directory / "piece.json"
        if ready.exists():
            if read_json(ready)["job"] != job:
                raise ValueError("cache metadata mismatch")
            return key, "reused"
        if (directory / "asd").exists():
            raise ValueError(f"incomplete job requires review: {directory}")
        write_json(directory / "request.json", job)
        command = [sys.executable, str(Path(__file__).resolve()), "_worker", "--job", str(directory / "request.json"),
                   "--directory", str(directory), "--asd-project", str(args.asd_project)]
        begin = time.perf_counter()
        with (directory / "worker.log").open("w") as log:
            result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, env=environment, timeout=180)
        if result.returncode:
            raise ValueError(f"ASD job failed ({result.returncode}): {directory / 'worker.log'}")
        if not ready.is_file():
            raise ValueError(f"ASD job did not produce a coverage-checked result: {directory}")
        print(f"Done {Path(job['source']['path']).name}: "
              f"{len(read_json(ready)['padded_balls_m'])} balls in {time.perf_counter()-begin:.1f}s", flush=True)
        return key, "computed"

    with ThreadPoolExecutor(max_workers=args.workers) as executor:
        futures = [executor.submit(run, key, job) for key, job in jobs.items()]
        for future in as_completed(futures):
            future.result()
    model = {"format": "microi_mpc.offline_sphere_model.v1", "robot": "Agilebot_GBT_C12A",
             "units": {"length": "m", "joint": "rad"}, "purpose": "offline approximation; not a runtime default",
             "coordinate_convention": "sphere centers in each named body frame; URDF joint coordinates",
             "reference_geometry": "only URDF-declared convex pieces used by the current MORA loader",
             "scope": "bare arm including base; scene-mounted tools excluded",
             "scene": scene, "arm_urdf": urdf.relative_to(REPO).as_posix(), "arm_urdf_sha256": digest(urdf),
             "asd": provenance, "parameters": {"spacing_m": args.spacing, "outward_m": args.outward,
                 "inward_m": 0.0, "solver_seconds_per_piece": args.solver_seconds},
             "coverage": {"numerical_volume_cover_checked": True, "formal_interval_certificate": False,
                          "outward_error_certified": False, "basis": "piecewise convex lattice cover plus radius padding"},
             "bodies": []}
    sphere_id = 0
    for source_body in bodies:
        body = copy.deepcopy(source_body)
        body["spheres"] = []
        for piece in body["pieces"]:
            result = read_json(args.cache / piece["job_key"] / "piece.json")
            piece["coverage"] = result["coverage"]
            piece["asd_ball_count"] = result["asd"]["ball_count"]
            piece["asd_optimal"] = result["asd"]["optimal"]
            piece["asd_count_bounds"] = [result["asd"]["lower_bound"], result["asd"]["upper_bound"]]
            piece["raw_result_sha256"] = digest(args.cache / piece["job_key"] / "asd/result.json")
            matrix = np.asarray(piece["T_body_mesh"])
            for local_index, row in enumerate(result["padded_balls_m"]):
                ball = {"id": sphere_id, "center_m": transform(np.asarray(row[:3]), matrix).tolist(),
                        "radius_m": row[3], "raw_radius_m": result["raw_balls_m"][local_index][3],
                        "source_piece": piece["path"], "source_ball_index": local_index}
                body["spheres"].append(ball)
                sphere_id += 1
        model["bodies"].append(body)
        print(f"Body {body['id']}: {len(body['spheres'])} spheres", flush=True)
    model["sphere_count"] = sphere_id
    write_model(model, args.output)
    print(f"Exported {sphere_id} spheres: {args.output / 'model.json'}", flush=True)


def write_model(model: dict, output: Path) -> None:
    write_json(output / "model.json", model)
    with (output / "spheres.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["id", "body", "center_x_m", "center_y_m", "center_z_m", "radius_m", "raw_radius_m"])
        for body in model["bodies"]:
            for ball in body["spheres"]:
                writer.writerow([ball["id"], body["id"], *ball["center_m"], ball["radius_m"], ball["raw_radius_m"]])
    exported_urdf(model, REPO / model["arm_urdf"], output / model.get("sphere_urdf", "c12a_spheres.urdf"))


def validate(model_path: Path) -> dict:
    """Re-read exports and recheck their declared full-volume coverage method."""
    model = read_json(model_path)
    if "precision_cover" in model:
        from build_c12a_sphere_precision import validate_precision
        return validate_precision(model_path)
    if model["format"] != "microi_mpc.offline_sphere_model.v1" or \
            model["units"] != {"length": "m", "joint": "rad"}:
        raise ValueError("unexpected model format or units")
    scene = REPO / Path(model["scene"]["scene"]).parent
    expected_bodies, source_urdf, expected_scene = inventory(scene)
    if expected_scene != model["scene"] or digest(source_urdf) != model["arm_urdf_sha256"]:
        raise ValueError("stale scene or URDF provenance")
    if [b["id"] for b in model["bodies"]] != [b["id"] for b in expected_bodies]:
        raise ValueError("missing or unexpected robot body")
    folder = model_path.parent
    exported = ET.parse(folder / model.get("sphere_urdf", "c12a_spheres.urdf")).getroot()
    source = ET.parse(source_urdf).getroot()
    # Sphere replacement must preserve the original joint chain.
    if [ET.tostring(j) for j in exported.findall("joint")] != [ET.tostring(j) for j in source.findall("joint")]:
        # XML pretty-printing changes whitespace, so compare structural values.
        def structure(element):
            return element.tag, element.attrib, [structure(child) for child in element]
        if [structure(j) for j in exported.findall("joint")] != [structure(j) for j in source.findall("joint")]:
            raise ValueError("export changed the source joint chain")
    with (folder / "spheres.csv").open() as csv_stream:
        csv_records = list(csv.DictReader(csv_stream))
    all_spheres = [s for b in model["bodies"] for s in b["spheres"]]
    if len(csv_records) != model["sphere_count"] or len(all_spheres) != model["sphere_count"] or \
            [s["id"] for s in all_spheres] != list(range(model["sphere_count"])):
        raise ValueError("sphere count or stable IDs disagree")
    report = {"passed": True, "model_sha256": digest(model_path), "sphere_count": len(all_spheres),
              "scope": model["scope"], "body_count": len(model["bodies"]), "pieces": [],
              "checks": ["source hashes", "declared-piece inventory", "JSON/CSV/URDF equality",
                         "unchanged joint chain", "full convex-cover lattices", "independent probes"],
              "formal_interval_certificate": False, "outward_error_certified": False}
    reduction = model.get("reduction")
    cap = model.get("radius_cap")
    settings = cap or reduction
    spacing = settings["coverage_spacing_m"] if settings else model["parameters"]["spacing_m"]
    max_points = settings["maximum_bounding_lattice_points_per_piece"] if settings else 6_000_000
    link_spacings = cap.get("coverage_spacing_by_body_m", {}) if cap else {}
    if set(link_spacings) - {b["id"] for b in model["bodies"]}:
        raise ValueError("unknown link in coverage spacings")
    report["coverage_spacing_m"] = spacing
    report["coverage_spacing_by_body_m"] = link_spacings
    report["coverage_sphere_scope"] = "all spheres of the same link" if reduction else "source piece only"
    if reduction and (not reduction["centers_and_radii_unchanged"] or reduction["output_sphere_count"] != len(all_spheres)):
        raise ValueError("inconsistent reduction metadata")
    original_offset = 0
    for body, expected in zip(model["bodies"], expected_bodies):
        body_spacing = link_spacings.get(body["id"], spacing)
        pieces = body["pieces"]
        if len(pieces) != len(expected["pieces"]):
            raise ValueError("declared piece count mismatch")
        link = exported.find(f"link[@name='{body['id']}']")
        collisions = link.findall("collision")
        if len(collisions) != len(body["spheres"]):
            raise ValueError("URDF sphere count mismatch")
        for ball, collision in zip(body["spheres"], collisions):
            csv_ball = csv_records[ball["id"]]
            row = [*ball["center_m"], ball["radius_m"], ball["raw_radius_m"]]
            csv_row = [float(csv_ball[k]) for k in ("center_x_m", "center_y_m", "center_z_m", "radius_m", "raw_radius_m")]
            urdf_ball = collision.find("geometry/sphere")
            if csv_ball["body"] != body["id"] or int(csv_ball["id"]) != ball["id"] or \
                    csv_row != row or urdf_ball is None or \
                    float(urdf_ball.get("radius")) != ball["radius_m"] or \
                    not np.allclose(origin(collision.find("origin"))[:3, 3], ball["center_m"], atol=0, rtol=0):
                raise ValueError("JSON/CSV/URDF sphere mismatch")
        for piece, expected_piece in zip(pieces, expected["pieces"]):
            if any(piece[k] != expected_piece[k] for k in ("path", "sha256", "T_body_mesh")):
                raise ValueError("source mesh hash or transform mismatch")
            spheres = [s for s in body["spheres"] if s["source_piece"] == piece["path"]]
            indices = [s["source_ball_index"] for s in spheres]
            if reduction:
                if len(spheres) != piece["selected_ball_count"] or indices != sorted(set(indices)) or \
                        any(i < 0 or i >= piece["asd_ball_count"] for i in indices):
                    raise ValueError("reduced piece sphere inventory mismatch")
                if [s["reduction_input_id"] for s in spheres] != [original_offset + i for i in indices]:
                    raise ValueError("selected IDs do not match the ASD candidate inventory")
            elif len(spheres) != piece["asd_ball_count"] or indices != list(range(len(spheres))):
                raise ValueError("piece sphere inventory mismatch")
            covering_spheres = body["spheres"] if reduction else spheres
            centers = transform([s["center_m"] for s in covering_spheres], np.linalg.inv(piece["T_body_mesh"]))
            final_balls = np.column_stack([centers, [s["radius_m"] for s in covering_spheres]])
            increments = np.array([(s["radius_before_cap_m"] if cap else s["radius_m"]) -
                                   s["raw_radius_m"] for s in spheres])
            if not np.allclose(increments, piece["coverage"]["radius_padding_m"], atol=1e-15, rtol=0):
                raise ValueError("radius padding inconsistent with coverage metadata")
            mesh = trimesh.load_mesh(REPO / piece["path"], process=True)
            if cap:
                hull = ConvexHull(mesh.vertices)
                planes = hull.equations / np.linalg.norm(hull.equations[:, :3], axis=1)[:, None]
                own_centers = transform([s["center_m"] for s in spheres], np.linalg.inv(piece["T_body_mesh"]))
                for ball, center in zip(spheres, own_centers):
                    clearance = -float(np.max(planes[:, :3] @ center + planes[:, 3]))
                    allowed = clearance + cap["requested_max_outward_m"] - cap["numeric_reserve_m"]
                    expected_radius = min(ball["radius_before_cap_m"], allowed)
                    if clearance <= 0 or ball["radius_m"] <= 0 or \
                            abs(ball["radius_m"] - expected_radius) > 1e-15:
                        raise ValueError("sphere radius violates source-convex cap or shrink-only provenance")
            _, check = padded_cover(mesh, final_balls, body_spacing, max_points)
            # The existing exported radii, without another inflation, must cover
            # every lattice point with at least the nearest-point half diagonal.
            if check["maximum_raw_grid_gap_m"] > -check["half_diagonal_m"] + 1e-12 or \
                    check["raw_maximum_source_vertex_gap_m"] > 0 or check["maximum_raw_probe_gap_m"] > 0:
                raise ValueError(f"exported spheres fail volume cover: {piece['path']}")
            report["pieces"].append({"body": body["id"], "source": piece["path"],
                "sphere_count": len(spheres), "checked_lattice_points": check["checked_lattice_points"],
                "covering_sphere_count": len(covering_spheres),
                "coverage_spacing_m": body_spacing,
                "maximum_exported_grid_gap_m": check["maximum_raw_grid_gap_m"],
                "independent_probe_count": check["independent_probe_count"],
                "maximum_exported_probe_gap_m": check["maximum_raw_probe_gap_m"],
                "required_grid_gap_m": -check["half_diagonal_m"]})
            original_offset += piece["asd_ball_count"]
    if reduction and reduction["input_sphere_count"] != original_offset:
        raise ValueError("input sphere count does not match the ASD candidate inventory")
    if cap:
        changed = sum(s["radius_m"] < s["radius_before_cap_m"] for s in all_spheres)
        if cap["input_sphere_count"] != len(all_spheres) or changed != cap["changed_ball_count"]:
            raise ValueError("radius cap changes sphere count or has inconsistent change metadata")
        report["radius_cap_checked_m"] = cap["requested_max_outward_m"]
        report["checks"].extend(["source-convex outward radius cap", "pre-cap radius provenance"])
    report["checked_lattice_points"] = sum(p["checked_lattice_points"] for p in report["pieces"])
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    generate = sub.add_parser("build")
    generate.add_argument("--asd-project", type=Path, default=ASD_DEFAULT)
    generate.add_argument("--scene", type=Path, default=SCENE_DEFAULT)
    generate.add_argument("--cache", type=Path, default=REPO / "build-deps/c12a-spheres/jobs")
    generate.add_argument("--output", type=Path, required=True,
                          help="explicit destination for the legacy padded-sphere workflow; use build_c12a_sphere_budget.py for the current model")
    generate.add_argument("--spacing", type=float, default=.002)
    generate.add_argument("--outward", type=float, default=.004)
    generate.add_argument("--solver-seconds", type=float, default=5)
    generate.add_argument("--workers", type=int, choices=(1, 2), default=2)
    check = sub.add_parser("validate")
    check.add_argument("--model", type=Path, default=REPO / "assets/sphere_models/c12a_10mm/model.json")
    process = sub.add_parser("_worker")
    process.add_argument("--job", type=Path, required=True)
    process.add_argument("--directory", type=Path, required=True)
    process.add_argument("--asd-project", type=Path, required=True)
    args = parser.parse_args()
    if args.action == "_worker":
        worker(args)
    elif args.action == "validate":
        report = validate(args.model.resolve())
        write_json(args.model.parent / "validation.json", report)
        if report.get("method") == "adaptive_convex_box_cover":
            print(f"PASS: {report['sphere_count']} spheres, {report['visited_boxes']} adaptive boxes")
        else:
            print(f"PASS: {report['sphere_count']} spheres, {report['checked_lattice_points']} lattice points")
    else:
        if not all(math.isfinite(x) for x in (args.spacing, args.outward, args.solver_seconds)) or \
                args.spacing <= 0 or args.outward < 0 or args.solver_seconds <= 0:
            parser.error("invalid geometry or solve parameters")
        args.cache = args.cache.resolve()
        args.output = args.output.resolve()
        build(args)


if __name__ == "__main__":
    main()
