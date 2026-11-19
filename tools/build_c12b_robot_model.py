#!/usr/bin/env python3
"""Export the connected bare C12B's visual/kinematic model and SI limits.

Uses controller DH/limits captured by agilebot_hardware.py, and the device's
matching model assets. Controller FK calls are calculations, never motion.
Collision decomposition and sphere binding are separate required stages; this
export deliberately does not label visual meshes as convex collision bodies.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import urllib.request
import xml.etree.ElementTree as ET

import numpy as np

from agilebot_hardware import ReadOnlyWeb, finite, _NoRedirect


def rotation(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def pose(xyz, rpy):
    out = np.eye(4)
    out[:3, :3] = rotation(rpy)
    out[:3, 3] = xyz
    return out


def fk(manifest, q):
    transform = np.eye(4)
    for origin, angle in zip(manifest["geometry"][:6], q):
        transform = transform @ pose(np.array(origin[:3]) * .001, origin[3:]) @ pose([0, 0, 0], [0, 0, angle])
    return transform @ pose(np.array(manifest["geometry"][6][:3]) * .001,
                            manifest["geometry"][6][3:])


def validate_manifest(profile, manifest):
    if profile["schema"] != "microimpc.agilebot-hardware.v1" or profile["robot"]["robotModel"] != "GBT-C12B":
        raise ValueError("require an observed GBT-C12B hardware profile")
    if manifest["name"] != "GBT-C12B" or manifest["schema"] != [f"ARM{i}" for i in range(1, 8)]:
        raise ValueError("unexpected device model inventory")
    if manifest["move"] != [f"{i}.rotation.z" for i in range(1, 7)]:
        raise ValueError("unsupported device joint axes")
    expected_dh = [[row[key] for key in ("d", "a", "alpha", "offset")] for row in manifest["dh"]]
    if np.array(expected_dh).shape != (7, 4) or not np.allclose(expected_dh, profile["dh"], atol=1e-8, rtol=0):
        raise ValueError("device mesh manifest and controller DH differ; calibrated adaptation is required")
    origins = np.array(manifest["geometry"], dtype=float)
    if origins.shape != (7, 6) or not np.isfinite(origins).all():
        raise ValueError("invalid link-origin table")
    # Present meshes have roll-only fixed frames. This avoids silently changing
    # Three.js XYZ Euler composition into URDF fixed-axis RPY semantics.
    if np.any(origins[:, 4:] != 0):
        raise ValueError("non-roll device frame needs an explicit Euler conversion")
    for name in ("position_min", "position_max", "velocity_max", "acceleration_max", "jerk_max"):
        if len(profile["limits"][name]) != 6:
            raise ValueError("six controller limits required")
        for value in profile["limits"][name]:
            finite(value)


def verify_controller_fk(web, manifest, profile, count=24):
    if count < 13 or count > 1000:
        raise ValueError("FK check needs 13..1000 poses")
    q_states = [np.zeros(6)]
    for axis in range(6):
        for sign in (-1, 1):
            q = np.zeros(6)
            q[axis] = sign * .2
            q_states.append(q)
    rng = np.random.default_rng(20261117)
    lower, upper = (np.array(profile["limits"][key]) for key in ("position_min", "position_max"))
    while len(q_states) < count:
        q_states.append(rng.uniform(np.maximum(lower, -1.0), np.minimum(upper, 2.0)))
    checks = []
    for q in q_states:
        response = web.rpc("/rpc/motion_control/axis_group/convertJointToCart", {
            "data1": {"data": [1, 0, 0]},
            "data2": {"data": np.rad2deg(q).tolist() + [0.0] * 3},
        })
        values = response["data"]["pose"]["data"]
        if len(values) != 6:
            raise ValueError("unexpected controller FK response")
        actual = pose(np.array(values[:3]) * .001, np.deg2rad(values[3:][::-1]))
        expected = fk(manifest, q)
        position_error = float(np.linalg.norm(actual[:3, 3] - expected[:3, 3]))
        rotation_error = float(np.linalg.norm(actual[:3, :3] - expected[:3, :3]))
        if position_error > 1e-6 or rotation_error > 1e-6:
            raise ValueError(f"controller/model FK mismatch: {position_error} m, {rotation_error} matrix norm")
        checks.append({"q_rad": q.tolist(), "controller_pose_mm_zyx_deg": values,
                       "position_error_m": position_error, "rotation_matrix_error": rotation_error})
    return {"passed": True, "poses": checks,
            "scope": "controller FK calculations at UF=0/TF=0; no robot motion or encoder calibration"}


def obj_triangles(raw):
    vertices, faces = [], []
    for line in raw.decode("utf-8-sig").splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == "v":
            if len(fields) != 4:
                raise ValueError("unsupported OBJ vertex")
            vertices.append([finite(float(value)) * .001 for value in fields[1:]])
        elif fields[0] == "f":
            if len(fields) != 4:
                raise ValueError("source OBJ must already have triangle faces")
            indices = [int(value.split("/")[0]) for value in fields[1:]]
            indices = [value - 1 if value > 0 else len(vertices) + value for value in indices]
            if any(index < 0 or index >= len(vertices) for index in indices):
                raise ValueError("invalid OBJ vertex index")
            faces.append(indices)
    if not vertices or not faces:
        raise ValueError("empty source model")
    return np.array(vertices), np.array(faces, dtype=np.int64)


def binary_stl(vertices, faces):
    out = bytearray(b"C12B device visual mesh, mm converted to m".ljust(80, b"\0"))
    out.extend(struct.pack("<I", len(faces)))
    triangles = vertices[faces]
    for triangle in triangles:
        normal = np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0])
        length = np.linalg.norm(normal)
        normal = normal / length if length else np.zeros(3)
        out.extend(struct.pack("<12fH", *normal, *triangle.ravel(), 0))
    return bytes(out)


def urdf_text(profile, manifest):
    robot = ET.Element("robot", name="Agilebot_GBT_C12B")
    robot.append(ET.Comment("Kinematics/collision only. Zero inertials are MORA parser placeholders; dynamics unavailable."))
    ET.SubElement(robot, "link", name="world")
    links = ["base_link", *(f"link{i}" for i in range(1, 7))]
    for index, name in enumerate(links):
        link = ET.SubElement(robot, "link", name=name)
        # MORA 1.6 requires an inertial object even for FK. No manufacturer
        # inertial data was supplied; zeros must never be used for dynamics.
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "origin", xyz="0 0 0", rpy="0 0 0")
        ET.SubElement(inertial, "mass", value="0")
        ET.SubElement(inertial, "inertia", ixx="0", ixy="0", ixz="0", iyy="0", iyz="0", izz="0")
        visual = ET.SubElement(link, "visual")
        ET.SubElement(visual, "origin", xyz="0 0 0", rpy="0 0 0")
        ET.SubElement(ET.SubElement(visual, "geometry"), "mesh", filename=f"meshes/{name}.STL")
    fixed = ET.SubElement(robot, "joint", name="world", type="fixed")
    ET.SubElement(fixed, "parent", link="world")
    ET.SubElement(fixed, "child", link="base_link")
    values = profile["limits"]
    parameters = {item["name"]: item["value"] for item in profile["parameters"]}
    for index in range(6):
        joint = ET.SubElement(robot, "joint", name=f"joint{index + 1}", type="revolute")
        origin = manifest["geometry"][index]
        ET.SubElement(joint, "origin", xyz=" ".join(format(value * .001, ".17g") for value in origin[:3]),
                      rpy=" ".join(format(value, ".17g") for value in origin[3:]))
        ET.SubElement(joint, "parent", link=links[index])
        ET.SubElement(joint, "child", link=links[index + 1])
        ET.SubElement(joint, "axis", xyz="0 0 1")
        ET.SubElement(joint, "limit", **{key: format(value, ".17g") for key, value in {
            "lower": values["position_min"][index], "upper": values["position_max"][index],
            "velocity": values["velocity_max"][index], "acceleration": values["acceleration_max"][index],
            "jerk": values["jerk_max"][index], "effort": parameters[f"axis{index + 1} - torque max"],
        }.items()})
    if any(value != 0 for value in manifest["geometry"][6]):
        raise ValueError("nonidentity final device frame is not supported by this export")
    ET.indent(robot, space="  ")
    return ET.tostring(robot, encoding="unicode") + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--web-url", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--verify-poses", type=int, default=24)
    parser.add_argument("--bare-flange-confirmed", action="store_true")
    args = parser.parse_args()
    if not args.bare_flange_confirmed:
        raise ValueError("this model requires the operator to confirm a bare flange")
    if args.output.exists():
        raise ValueError("choose a new output directory; existing assets are never overwritten")
    profile = json.loads(args.profile.read_text())
    web = ReadOnlyWeb(args.web_url)
    if web.page("/main_page/get_controller_model_info") != profile["robot"]:
        raise ValueError("connected robot differs from supplied hardware profile")
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), _NoRedirect())

    def download(name):
        if name != "manifest.json" and name not in [f"ARM{i}.obj" for i in range(1, 8)]:
            raise ValueError("unsupported device asset")
        with opener.open(web.base_url + "/static/robots/GBT-C12B/" + name, timeout=10) as response:
            data = response.read((16 << 20) + 1)
        if len(data) > 16 << 20:
            raise ValueError("device mesh exceeds download limit")
        return data

    manifest_raw = download("manifest.json")
    manifest = json.loads(manifest_raw.decode("utf-8-sig"))
    validate_manifest(profile, manifest)
    validation = verify_controller_fk(web, manifest, profile, args.verify_poses)
    urdf = urdf_text(profile, manifest)
    assets = {}
    for index, link in enumerate(["base_link", *(f"link{i}" for i in range(1, 7))]):
        name = f"ARM{index + 1}.obj"
        raw = download(name)
        vertices, faces = obj_triangles(raw)
        stl = binary_stl(vertices, faces)
        assets[link] = {"source": name, "source_sha256": hashlib.sha256(raw).hexdigest(),
                        "mesh_sha256": hashlib.sha256(stl).hexdigest(),
                        "vertices": len(vertices), "triangles": len(faces),
                        "bounds_m": [vertices.min(axis=0).tolist(), vertices.max(axis=0).tolist()]}
        (args.output / "source").mkdir(parents=True, exist_ok=True)
        (args.output / "meshes").mkdir(exist_ok=True)
        (args.output / "source" / name).write_bytes(raw)
        (args.output / "meshes" / f"{link}.STL").write_bytes(stl)
    (args.output / "source" / "manifest.json").write_bytes(manifest_raw)
    (args.output / "source" / "hardware_profile.json").write_bytes(args.profile.read_bytes())
    (args.output / "robot_link.urdf").write_text(urdf)
    (args.output / "fk_validation.json").write_text(json.dumps(validation, indent=2) + "\n")
    metadata = {"schema": "microimpc.c12b-device-model.v1", "robot_model": "GBT-C12B",
                "robot_hardware": profile["robot"]["robotHardware"],
                "controller_version": profile["controller_version"], "source_web_origin": web.base_url,
                "hardware_profile_sha256": hashlib.sha256(args.profile.read_bytes()).hexdigest(),
                "urdf_sha256": hashlib.sha256(urdf.encode()).hexdigest(), "dh": profile["dh"],
                "limits": profile["limits"], "mesh_inventory": assets,
                "controller_fk_passed": True, "bare_flange_operator_confirmed": True,
                "dynamics_available": False,
                "inertial_policy": "zero MORA parsing placeholders; no dynamics use",
                "collision_ready": False, "sphere_binding_ready": False,
                "scope": "kinematic/visual export; collision decomposition and coverage checks still required"}
    (args.output / "model_source.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(json.dumps({"output": str(args.output), "fk_poses": len(validation["poses"]),
                      "max_fk_position_error_m": max(row["position_error_m"] for row in validation["poses"]),
                      "collision_ready": False, "mesh_count": len(assets)}))


if __name__ == "__main__":
    main()
