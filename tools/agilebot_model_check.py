"""Offline model checks shared by cabinet inspection and sender preparation."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from agilebot_hardware import finite


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def check_model(profile, urdf):
    """Reject a robot-name or limit mismatch before opening trajectory TCP."""
    if profile.get("schema") != "microimpc.agilebot-hardware.v1" or profile.get("read_only") is not True:
        raise ValueError("require a read-only cabinet hardware profile")
    urdf = Path(urdf).resolve()
    xml = ET.parse(urdf).getroot()
    model = profile["robot"]["robotModel"]
    if model not in ("GBT-C12A", "GBT-C12B") or xml.attrib.get("name") != "Agilebot_" + model.replace("-", "_"):
        raise ValueError(f"connected {model} does not match URDF {xml.attrib.get('name')}; do not reuse another robot's sphere binding")
    joints = [joint for joint in xml.findall("joint") if joint.attrib.get("type") not in ("fixed", "floating")]
    limits = profile["limits"]
    if len(joints) != 6 or limits["dof"] != 6:
        raise ValueError("cabinet adaptation requires six modeled joints")
    for axis, joint in enumerate(joints):
        bound = joint.find("limit")
        if bound is None:
            raise ValueError("missing model joint limit")
        lower, upper = (finite(float(bound.attrib[name])) for name in ("lower", "upper"))
        if lower >= upper or lower < finite(limits["position_min"][axis]) - 1e-9 or upper > finite(limits["position_max"][axis]) + 1e-9:
            raise ValueError(f"model position bounds exceed cabinet limits on joint {axis + 1}")
        for attribute, field in (("velocity", "velocity_max"), ("acceleration", "acceleration_max"), ("jerk", "jerk_max")):
            value = finite(float(bound.attrib[attribute]))
            if value <= 0 or value > finite(limits[field][axis]) + 1e-9:
                raise ValueError(f"model {attribute} exceeds cabinet limit on joint {axis + 1}")
    if model == "GBT-C12B":
        source = json.loads((urdf.parent / "model_source.json").read_text())
        proof = json.loads((urdf.parent / "mora_validation.json").read_text())
        if source["urdf_sha256"] != sha(urdf) or proof.get("urdf_sha256") != sha(urdf) or proof.get("passed") is not True:
            raise ValueError("C12B URDF needs a current passing native MORA validation")
        if proof.get("hardware_profile_sha256") != source["hardware_profile_sha256"] or proof.get("fk_capture_sha256") != sha(urdf.parent / "fk_validation.json"):
            raise ValueError("C12B FK proof differs from its recorded model inputs")
        if source["robot_hardware"] != profile["robot"]["robotHardware"] or source["controller_version"] != profile["controller_version"]:
            raise ValueError("C12B hardware or controller version changed; repeat native FK validation")
        if len(profile["dh"]) != 7 or any(len(row) != 4 for row in profile["dh"]):
            raise ValueError("invalid cabinet DH table")
        if any(abs(finite(a) - finite(b)) > 1e-8 for old, new in zip(source["dh"], profile["dh"]) for a, b in zip(old, new)):
            raise ValueError("C12B controller DH changed; rebuild and validate the model")
    return {"robot_model": model, "urdf_sha256": sha(urdf), "limits_within_controller": True}


def capture_for_session(session, urdf, output):
    """Only getters; does not open trajectory transport or alter robot state."""
    from agilebot_hardware import ReadOnlyWeb, inspect
    profile = inspect(ReadOnlyWeb(session["controller_web_origin"]), session["controller_ip"])
    match = check_model(profile, urdf)
    output = Path(output).resolve()
    output.write_text(json.dumps(profile, ensure_ascii=False, allow_nan=False, indent=2) + "\n")
    session["hardware_profile_path"] = str(output)
    session["hardware_profile_sha256"] = sha(output)
    return match
