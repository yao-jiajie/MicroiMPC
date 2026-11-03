#!/usr/bin/env python3
"""Build a larger static field and preserve every original overlap control.

The exported MORA geometry and 2 mm lattice stay fixed. Additional controls are
sampled from the same signed convex geometry; no extrapolation or fallback is
used. Point and solid-geometry audits are required before binding a robot.
"""
from __future__ import annotations

import copy
import json
import os
from pathlib import Path
import subprocess
import sys

for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(name, "1")

import numpy as np

from bind_environment_bspline import verify_field
from build_c12a_sphere_model import REPO, read_json, write_json
from build_environment_bspline import ASSET, EXTERNAL, NATIVE, control_box, sha


def main() -> None:
    source = verify_field(ASSET)
    binding = read_json(REPO/"assets/environment_fields/c12a_per_link_30mm/manifest.json")
    lower = np.array([-.80, -.35, -.10])
    upper = np.array([.35, 1.25, 1.20])
    first, end = control_box(lower, upper, source["resolution_m"])
    identity = {"geometry_sha256": source["geometry_sha256"], "lower": lower.tolist(),
                "upper": upper.tolist(), "resolution_m": source["resolution_m"], "cap_m": source["cap_m"]}
    import hashlib
    key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()[:20]
    directory = REPO/"build-deps/environment-bspline/fields"/("expanded_"+key)
    asset = REPO/"assets/environment_fields/c12a_expanded"
    directory.mkdir(parents=True, exist_ok=True)
    asset.mkdir(parents=True, exist_ok=True)
    original_directory = REPO/source["cache_directory"]
    (directory/"geometry.json").write_bytes((original_directory/"geometry.json").read_bytes())
    request = {"field_directory": str(directory), "geometry_json": str(directory/"geometry.json"),
        "source_geometry_sha256": source["geometry_sha256"], "control_lower": first.tolist(),
        "control_upper_exclusive": end.tolist(), "resolution_m": source["resolution_m"],
        "cap_m": source["cap_m"], "threads": 8, "build_chunk_points": 131072, "max_output_bytes": 4*1024**3}
    write_json(directory/"build_request.json", request)
    if not (directory/"field.unsealed.json").exists():
        subprocess.run([sys.executable, str(EXTERNAL/"methods/method_05_bspline/signed_field.py"),
                        str(directory/"build_request.json")], check=True)
    metadata = read_json(directory/"field.unsealed.json")
    previous = read_json(original_directory/"field.json")
    dims = end-first
    old_first, old_end = np.array(previous["control_lower"]), np.array(previous["control_upper_exclusive"])
    old_dims = old_end-old_first
    controls = np.memmap(directory/"controls.float64.bin", dtype="<f8", mode="r+", shape=tuple(dims[::-1]))
    old_controls = np.memmap(original_directory/"controls.float64.bin", dtype="<f8", mode="r", shape=tuple(old_dims[::-1]))
    offset = old_first-first
    difference = 0.
    for z in range(0, old_dims[2], 16):
        count = min(16, old_dims[2]-z)
        target = controls[z+offset[2]:z+offset[2]+count,
                          offset[1]:offset[1]+old_dims[1], offset[0]:offset[0]+old_dims[0]]
        original = old_controls[z:z+count]
        difference = max(difference, float(np.max(np.abs(target-original))))
        if difference > 1e-10:
            raise ValueError("newly sampled overlap differs from the immutable original field")
        target[:] = original
    controls.flush()
    metadata.update({"data_sha256": sha(directory/"controls.float64.bin"), "query_lower_m": lower.tolist(),
        "query_upper_m": upper.tolist(), "covers_complete_robot_workspace": False,
        "overlap_controls_copied_exactly": True, "original_control_data_sha256": source["control_data_sha256"],
        "overlap_resampling_max_difference_m": difference, "expansion_tool_sha256": sha(Path(__file__))})
    write_json(directory/"field.json", metadata)

    model = read_json(REPO/binding["sphere_model"])
    count = model["sphere_count"]
    query_directory = REPO/binding["query_cache_directory"]
    sphere_points = np.fromfile(query_directory/"query_points.float64.bin", dtype="<f8").reshape(-1, 3)[:65*count]
    rng = np.random.default_rng(20261104)
    random = lower+.004+rng.random((4096, 3))*(upper-lower-.008)
    base, epsilon = random[:128], 1e-6
    differences = np.concatenate([base+sign*epsilon*np.eye(3)[axis] for axis in range(3) for sign in (1, -1)])
    points = np.vstack((sphere_points, random, differences))
    points.astype("<f8").tofile(directory/"query_points.float64.bin")
    (directory/"q_states.json").write_bytes((query_directory/"q_states.json").read_bytes())
    manifest = copy.deepcopy(source)
    manifest.update({"scope": "expanded finite offline query domain for the per-link sphere experiment",
        "sphere_model": binding["sphere_model"], "sphere_model_sha256": binding["sphere_model_sha256"],
        "sphere_count": count, "source_example_sha256": binding["source_example_sha256"],
        "query_lower_m": lower.tolist(), "query_upper_m": upper.tolist(),
        "control_dimensions": dims.tolist(), "control_count": int(np.prod(dims)), "control_bytes": int(np.prod(dims))*8,
        "cache_directory": str(directory.relative_to(REPO)), "field_metadata_sha256": sha(directory/"field.json"),
        "control_data_sha256": metadata["data_sha256"], "query_points": len(points), "sphere_query_points": len(sphere_points),
        "gradient_base_first": len(sphere_points), "finite_difference_first": len(sphere_points)+len(random),
        "query_data_sha256": sha(directory/"query_points.float64.bin"), "q_states_sha256": sha(directory/"q_states.json"),
        "native_probe_binary_sha256": sha(NATIVE/"bspline_point_probe"),
        "original_field_manifest": str((ASSET/"manifest.json").relative_to(REPO)),
        "original_field_manifest_sha256": sha(ASSET/"manifest.json"),
        "original_overlap_controls_preserved": True, "expansion_tool_sha256": sha(Path(__file__))})
    write_json(asset/"manifest.json", manifest)
    print(f"Expanded field prepared: {directory}; overlap difference {difference:g} m", flush=True)


if __name__ == "__main__":
    main()
