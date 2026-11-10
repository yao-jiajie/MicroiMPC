#!/usr/bin/env python3
"""Extend the finite static field for offline frame target design.

Existing controls are copied exactly. New controls use the pinned reference
signed geometry algorithm; all point, solid-cover and binding checks run before
the independent driver may use this asset. Product/comparison assets stay fixed.
"""
from __future__ import annotations

import argparse
import copy
import multiprocessing as mp
import os
from pathlib import Path
import subprocess
import sys
import time

for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[name] = "1"

import numpy as np

import bind_environment_bspline as binding
from build_c12a_sphere_model import REPO, read_json, write_json
from build_environment_bspline import EXTERNAL, NATIVE, control_box, external_module, sha

FIELD = REPO / "assets/environment_fields/c12a_directional"
BOUND = REPO / "assets/environment_fields/c12a_directional_30mm"


def worker_init(geometry, output, dimensions, old_lower, old_upper, origin, spacing, cap):
    global MODULE, PARTS, VERTICES, FACES, DATA, DIMS, OLD_LOWER, OLD_UPPER, ORIGIN, SPACING, CAP
    MODULE = external_module(EXTERNAL)
    PARTS, VERTICES, FACES = MODULE.geometry(geometry)
    DIMS, OLD_LOWER, OLD_UPPER = np.array(dimensions), np.array(old_lower), np.array(old_upper)
    ORIGIN, SPACING, CAP = np.array(origin), spacing, cap
    DATA = np.memmap(output, dtype="<f8", mode="r+", shape=tuple(DIMS[::-1]))


def worker_chunk(bounds):
    begin, end = bounds
    index = np.arange(begin, end, dtype=np.int64)
    xyz = np.column_stack((index % DIMS[0], (index // DIMS[0]) % DIMS[1], index // (DIMS[0] * DIMS[1])))
    xyz = xyz[~np.all((xyz >= OLD_LOWER) & (xyz < OLD_UPPER), axis=1)]
    if not len(xyz):
        return 0
    values = MODULE.direct_signed(ORIGIN + xyz * SPACING, PARTS, VERTICES, FACES)
    DATA[xyz[:, 2], xyz[:, 1], xyz[:, 0]] = np.minimum(CAP, values)
    return len(xyz)


def prepare(frame=False):
    global FIELD, BOUND
    source_asset = REPO / ("assets/environment_fields/c12a_directional" if frame else "assets/environment_fields/c12a_expanded")
    cache_name = "frame" if frame else "directional"
    if frame:
        FIELD = REPO / "assets/environment_fields/c12a_frame"
        BOUND = REPO / "assets/environment_fields/c12a_frame_30mm"
    source = binding.verify_field(source_asset)
    old_directory = REPO / source["cache_directory"]
    lower = np.asarray(source["query_lower_m"])
    upper = np.asarray(source["query_upper_m"])
    upper[0] = .60
    if frame:
        lower[0], lower[2] = -.95, -.20
    first, end = control_box(lower, upper, source["resolution_m"])
    old_meta = read_json(old_directory / "field.json")
    old_first = np.asarray(old_meta["control_lower"])
    old_end = np.asarray(old_meta["control_upper_exclusive"])
    if np.any(first > old_first) or np.any(end < old_end):
        raise ValueError("the new domain must contain every original control")
    offset = old_first-first
    directory = REPO / f"build-deps/environment-bspline/{cache_name}_field"
    directory.mkdir(parents=True, exist_ok=True)
    FIELD.mkdir(parents=True, exist_ok=True)
    (directory / "geometry.json").write_bytes((old_directory / "geometry.json").read_bytes())
    dims = end - first
    old_dims = np.asarray(source["control_dimensions"])
    output = directory / "controls.float64.bin"
    metadata_path = directory / "field.json"
    started = time.perf_counter()
    if not metadata_path.exists():
        # A failed preparation has no sealed manifest and cannot enter runtime.
        partial = directory / "controls.float64.partial"
        data = np.memmap(partial, dtype="<f8", mode="w+", shape=tuple(dims[::-1]))
        original = np.memmap(old_directory / "controls.float64.bin", dtype="<f8", mode="r", shape=tuple(old_dims[::-1]))
        old_slice = tuple(slice(int(a), int(a+b)) for a, b in zip(offset[::-1], old_dims[::-1]))
        data[old_slice] = original
        data.flush()
        count = int(np.prod(dims)-np.prod(old_dims))
        volume = int(np.prod(dims))
        chunk = 262144
        print(f"Copied original controls; sampling {count} new controls with eight processes", flush=True)
        with mp.get_context("spawn").Pool(8, initializer=worker_init, initargs=(
            str(directory / "geometry.json"), str(partial), dims.tolist(), offset.tolist(), (offset+old_dims).tolist(),
            ((first + .5) * source["resolution_m"]).tolist(), source["resolution_m"], source["cap_m"])) as pool:
            completed, last = 0, time.perf_counter()
            for done in pool.imap_unordered(worker_chunk, [(i, min(i + chunk, volume)) for i in range(0, volume, chunk)]):
                completed += done
                if time.perf_counter() - last > 10 or completed == count:
                    print(f"New slab: {completed}/{count}", flush=True)
                    last = time.perf_counter()
        data.flush()
        for z in range(0, int(old_dims[2]), 8):
            stop = min(z+8, int(old_dims[2]))
            overlap = data[int(offset[2])+z:int(offset[2])+stop, old_slice[1], old_slice[2]]
            if not np.array_equal(overlap, original[z:stop]):
                raise ValueError("original overlap controls changed")
        minimum, maximum = np.inf, -np.inf
        for z in range(0, int(dims[2]), 8):
            if not np.isfinite(data[z:z+8]).all():
                raise ValueError("non-finite extended controls")
            minimum = min(minimum, float(data[z:z+8].min()))
            maximum = max(maximum, float(data[z:z+8].max()))
        del original, data
        partial.replace(output)
        metadata = copy.deepcopy(old_meta)
        metadata.update(control_lower=first.tolist(), control_upper_exclusive=end.tolist(), control_count=int(np.prod(dims)),
            field_bytes=int(np.prod(dims)) * 8, data_sha256=sha(output), query_lower_m=lower.tolist(), query_upper_m=upper.tolist(),
            min_m=minimum, max_m=maximum, whole_dataset_field=False,
            construction_scope="offline frame target experiment; original overlap copied exactly",
            original_control_data_sha256=source["control_data_sha256"], overlap_controls_copied_exactly=True,
            builder_elapsed_seconds=time.perf_counter()-started, extension_tool_sha256=sha(Path(__file__)))
        write_json(metadata_path, metadata)
    metadata = read_json(metadata_path)
    if metadata["original_control_data_sha256"] != source["control_data_sha256"] or sha(output) != metadata["data_sha256"]:
        raise ValueError("cached extension identity mismatch")
    original_queries = np.fromfile(old_directory / "query_points.float64.bin", dtype="<f8").reshape(-1, 3)
    sphere_points = original_queries[:source["sphere_query_points"]]
    rng = np.random.default_rng(20261109)
    random = lower+.004+rng.random((4096, 3))*(upper-lower-.008)
    base, epsilon = random[:128], 1e-6
    differences = np.concatenate([base+sign*epsilon*np.eye(3)[axis] for axis in range(3) for sign in (1, -1)])
    points = np.vstack((sphere_points, random, differences))
    points.astype("<f8").tofile(directory / "query_points.float64.bin")
    (directory / "q_states.json").write_bytes((old_directory / "q_states.json").read_bytes())
    manifest = copy.deepcopy(source)
    # A rebuilt exporter can have a different binary hash while publishing the
    # same snapshot. Compare every declared object before recording this build.
    snapshot_path = directory / "current_snapshot.json"
    subprocess.run(["bash", str(REPO / "build-deps/run_microimpc.sh"),
                    str(NATIVE / "export_static_environment"), str(snapshot_path)], check=True)
    snapshot = read_json(snapshot_path)
    published = {item["name"]: item for item in snapshot["objects"]}
    expected = {item["name"]: item for item in source["objects"]}
    if published.keys() != expected.keys() or any(
        published[name][key] != expected[name][key]
        for name in expected for key in ("T_world_mesh", "vertices", "triangles")
    ) or any(Path(published[name]["path"]).resolve() != (REPO / expected[name]["mesh"]).resolve()
             or not published[name]["collidable"] for name in expected):
        raise ValueError("current MORA snapshot differs from the field geometry")
    manifest.update(scope="independent directional-frame field; product and previous field unchanged",
        cache_directory=str(directory.relative_to(REPO)), query_lower_m=lower.tolist(), query_upper_m=upper.tolist(),
        control_dimensions=dims.tolist(), control_count=int(np.prod(dims)), control_bytes=int(np.prod(dims))*8,
        field_metadata_sha256=sha(metadata_path), control_data_sha256=metadata["data_sha256"],
        query_points=len(points), query_data_sha256=sha(directory / "query_points.float64.bin"),
        q_states_sha256=sha(directory / "q_states.json"), gradient_base_first=len(sphere_points),
        gradient_base_count=len(base), finite_difference_first=len(sphere_points)+len(random),
        finite_difference_epsilon_m=epsilon, native_probe_binary_sha256=sha(NATIVE / "bspline_point_probe"),
        original_field_manifest=str((source_asset / "manifest.json").relative_to(REPO)),
        original_field_manifest_sha256=sha(source_asset / "manifest.json"), extension_tool_sha256=sha(Path(__file__)),
        mora_exporter_binary_sha256=sha(NATIVE / "export_static_environment"),
        exporter_snapshot_verified_equal=True)
    write_json(FIELD / "manifest.json", manifest)
    subprocess.run([sys.executable, str(REPO / "tools/build_environment_bspline.py"), "validate", "--asset-dir", str(FIELD)], check=True)
    subprocess.run([sys.executable, str(REPO / "tools/audit_environment_bspline.py"), "--asset-dir", str(FIELD)], check=True)
    # Isolate binding query outputs as well as coefficients from the old asset.
    binding.CACHE = REPO / f"build-deps/environment-bspline/{cache_name}_binding"
    binding.bind(REPO / "assets/sphere_models/c12a_10mm/model.json", FIELD, BOUND)
    print(f"Verified directional binding: {BOUND}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frame", action="store_true", help="extend the right-side field toward lower/left predictions")
    prepare(parser.parse_args().frame)
