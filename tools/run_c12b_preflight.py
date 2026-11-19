#!/usr/bin/env python3
"""Read-only C12B cabinet/model inspection. Never opens trajectory transport."""
import argparse
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from agilebot_hardware import ReadOnlyWeb, inspect
from agilebot_model_check import check_model, sha
from optimized_realtime_build import REPO, verify


def check_sphere_binding(root, metadata):
    """Readiness is derived from current hashes, never just a stored boolean."""
    try:
        record = metadata['sphere_binding']
        model_path, manifest_path, check_path = (REPO / record[k] for k in ('model', 'manifest', 'validation'))
        model = json.loads(model_path.read_text())
        manifest = json.loads(manifest_path.read_text())
        checked = json.loads(check_path.read_text())
        sphere_check_path = model_path.parent / 'validation.json'
        sphere_check = json.loads(sphere_check_path.read_text())
        hashes = all(record[k + '_sha256'] == sha(path) for k, path in (
            ('model', model_path), ('manifest', manifest_path), ('validation', check_path)))
        current = (hashes and checked['passed'] and sphere_check['passed']
            and checked['source_manifest_sha256'] == sha(manifest_path)
            and sphere_check['model_sha256'] == manifest['sphere_model_sha256'] == sha(model_path)
            and manifest['sphere_validation_sha256'] == sha(sphere_check_path)
            and model['arm_urdf_sha256'] == sha(root / 'robot_link.urdf')
            and manifest['scene_sha256'] == sha(REPO / manifest['scene']))
        return bool(current)
    except (KeyError, OSError, ValueError):
        return False


def check_collision_assets(root):
    metadata = json.loads((root / "model_source.json").read_text())
    report_path = root / "collision_validation.json"
    report = json.loads(report_path.read_text())
    if metadata.get("collision_ready") is not True or metadata["collision_validation_sha256"] != sha(report_path):
        raise ValueError("missing or changed C12B virtual collision proxy report")
    if report.get("passed") is not True or report["urdf_sha256"] != sha(root / "robot_link.urdf"):
        raise ValueError("collision report does not match C12B URDF")
    if len(report["links"]) != 7:
        raise ValueError("require all seven C12B bodies")
    count = 0
    xml = ET.parse(root / "robot_link.urdf").getroot()
    for link in report["links"]:
        if not link["all_source_faces_covered"] or link["source_sha256"] != sha(root / "meshes" / (link["link"] + ".STL")):
            raise ValueError("C12B source visual/coverage changed")
        for part in link["convex_parts"]:
            if part["sha256"] != sha(root / part["path"]):
                raise ValueError("C12B convex collision proxy changed")
            if part.get("retained", True):
                count += 1
            else:
                owners = {p["path"] for p in link["convex_parts"] if p.get("retained", True)}
                if part["contained_by"] not in owners or part["containment_margin_m"] < 1e-8:
                    raise ValueError("invalid convex containment reduction")
        expected = {p["path"] for p in link["convex_parts"] if p.get("retained", True)}
        declared = {p.attrib["filename"] for p in xml.findall(f"link[@name='{link['link']}']/collision/geometry/convex")}
        if declared != expected:
            raise ValueError("URDF convex inventory differs from coverage/reduction report")
    return {"bodies": 7, "convex_parts": count, "all_visual_triangles_covered": True,
            "physical_geometry_validated": False, "outward_bound_to_visual_solid_m": None,
            "sphere_binding_ready": check_sphere_binding(root, metadata)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--web-url", default="http://10.27.1.254:5613")
    parser.add_argument("--controller-ip", default="10.27.1.2")
    parser.add_argument("--model-dir", type=Path, default=REPO / "assets/robot_models/agilebot_c12b_v3")
    parser.add_argument("--build-dir", type=Path, default=REPO / "build-deps/c12b-hardware/build")
    parser.add_argument("--output-dir", type=Path, default=REPO / "build-deps/c12b-hardware/preflight")
    parser.add_argument("--offline", action="store_true", help="use the captured profile; no network access")
    args = parser.parse_args()
    build, model = args.build_dir.resolve(), args.model_dir.resolve()
    identity = verify(build)
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    # Remove a previous success before any new inspection can fail.
    report_path = output / "preflight.json"
    report_path.unlink(missing_ok=True)
    profile_path = model / "source/hardware_profile.json"
    profile = json.loads(profile_path.read_text()) if args.offline else inspect(ReadOnlyWeb(args.web_url), args.controller_ip)
    if not args.offline:
        profile_path = output / "hardware_profile.json"
        profile_path.write_text(json.dumps(profile, ensure_ascii=False, allow_nan=False, indent=2) + "\n")
    checks = check_model(profile, model / "robot_link.urdf")
    collision = check_collision_assets(model)
    proof_path = output / "native_validation.json"
    proof_path.unlink(missing_ok=True)
    command = ["bash", str(REPO / "build-deps/run_microimpc.sh"), "env",
        "OMP_NUM_THREADS=1", "OPENBLAS_NUM_THREADS=1",
        "LD_LIBRARY_PATH=" + ":".join(str(path) for path in (
            build / "product-install/lib", REPO / "build-deps/hpipm-modern/install/lib",
            REPO / "build-deps/sdk-20261014/usr/local/lib", REPO / "build-deps/sdk-20261014/usr/lib",
            REPO / "build-deps/install/lib")),
        str(build / "native/robot_hardware_probe"), str(model / "robot_link.urdf"),
        str(profile_path), str(model / "fk_validation.json"), str(proof_path)]
    scene = REPO / "assets/machine_c12b_virtual"
    if scene.is_dir():
        command.append(str(scene))
    with (output / "native_validation.log").open("w") as log:
        subprocess.run(command, cwd=REPO, stdout=log, stderr=subprocess.STDOUT, timeout=60, check=True)
    proof = json.loads(proof_path.read_text())
    if proof.get("passed") is not True:
        raise ValueError("native C12B model/recording check failed")
    report = {"schema": "microimpc.c12b-preflight.v1", "model_checks_passed": True,
        "live_read_only_inspection": not args.offline, "model_check": checks,
        "hardware_profile_sha256": sha(profile_path), "collision_proxy": collision,
        "native_validation": proof, "native_probe_sha256": sha(build / "native/robot_hardware_probe"),
        "build": identity, "control_status": profile["control_status"],
        "general_version": profile["general_version"], "hardware_motion_ready": False,
        "trajectory_tcp_opened": False, "robot_motion_commanded": False,
        "pending": ["operator-confirmed accepted command at rest (not servo-only feedback)",
                    "controller trajectory mode and this firmware's trajectory protocol/ACK validation",
                    "physical robot geometry verification; current proxies are for virtual integration"]}
    if not collision['sphere_binding_ready']:
        report['pending'].append('C12B sphere asset and field binding before using the optimized B-spline sender')
    report_path.write_text(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2) + "\n")
    print(json.dumps({"model_checks_passed": True, "live_read_only_inspection": not args.offline,
        "robot": profile["robot"], "control_status": profile["control_status"],
        "hardware_motion_ready": False, "report": str(report_path)}, ensure_ascii=False))


if __name__ == "__main__":
    main()
