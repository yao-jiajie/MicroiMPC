#!/usr/bin/env python3
"""Bind a C12B arm to the unchanged, software-only CNC environment snapshot."""
import argparse
import hashlib
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-dir", type=Path, default=ROOT / "assets/robot_models/agilebot_c12b_v3")
    parser.add_argument("--field-asset", type=Path, default=ROOT / "assets/environment_fields/c12a_expanded")
    parser.add_argument("--output", type=Path, default=ROOT / "assets/machine_c12b_virtual")
    args = parser.parse_args()
    model, output = args.model_dir.resolve(), args.output.resolve()
    metadata = json.loads((model / "model_source.json").read_text())
    if metadata["robot_model"] != "GBT-C12B" or not metadata["collision_ready"]:
        raise ValueError("require the checked C12B virtual collision model")
    manifest_path = args.field_asset.resolve() / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    source_path = ROOT / manifest["scene"]
    if sha(source_path) != manifest["scene_sha256"]:
        raise ValueError("field source scene changed")
    source = json.loads(source_path.read_text())
    ids = {Path(obj["urdf"]).parent.name.removeprefix("device_") for obj in manifest["objects"]}
    devices = {}
    found = set()
    for category, entries in source["devices"].items():
        for entry in entries:
            if entry["id"] not in ids:
                continue
            if entry.get("mount", {}).get("parent_assembly_device_id"):
                raise ValueError("the reusable field must contain only fixed world devices")
            # Copy precisely the fields consumed by SceneLoader. Communication
            # settings, RTC tokens and process configuration are not duplicated.
            fixed = {key: entry[key] for key in ("id", "name", "is_enabled", "file_property", "mount", "tool_type") if key in entry}
            fixed["parameters"] = {"coord_design_transformation": entry.get("parameters", {}).get("coord_design_transformation", [0] * 6)}
            devices.setdefault(category, []).append(fixed)
            found.add(entry["id"])
    if found != ids:
        raise ValueError("field static device inventory differs from the source scene")
    devices["robot_arm"] = [{"id": "c12b_v3", "name": "GBT-C12B V3 bare flange (virtual cell)",
        "is_enabled": 2, "file_property": {"format": "urdf", "path": "/robot_link.urdf"},
        "parameters": {"coord_design_transformation": [0] * 6}}]
    output.mkdir(exist_ok=False)
    for device_id in sorted(ids):
        target = source_path.parent / ("device_" + device_id)
        (output / ("device_" + device_id)).symlink_to(os.path.relpath(target, output), target_is_directory=True)
    (output / "device_c12b_v3").symlink_to(os.path.relpath(model, output), target_is_directory=True)
    config = {"machine_config_version": "v1.0.0", "machine_id": "c12b_virtual", "name": "C12B virtual CNC test",
              "devices": devices, "environment_mode": "virtual", "robot_base_frame": True}
    (output / "config.json").write_text(json.dumps(config, ensure_ascii=False, indent=2) + "\n")
    proof = {"schema": "microimpc.c12b-static-scene-binding.v1", "physical_scene_validated": False,
        "source_scene": str(source_path.relative_to(ROOT)), "source_scene_sha256": sha(source_path),
        "field_manifest": str(manifest_path.relative_to(ROOT)), "field_manifest_sha256": sha(manifest_path),
        "scene_sha256": sha(output / "config.json"), "static_device_ids": sorted(ids),
        "robot_urdf_sha256": sha(model / "robot_link.urdf"), "static_geometry_unchanged": True}
    (output / "binding_source.json").write_text(json.dumps(proof, indent=2) + "\n")
    print(json.dumps(proof, indent=2))


if __name__ == "__main__":
    main()
