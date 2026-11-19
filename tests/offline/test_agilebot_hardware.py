"""Read-only cabinet protocol and C12B export checks; no network access."""
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import agilebot_hardware as hardware
import build_c12b_robot_model as model
from agilebot_model_check import check_model, capture_for_session
from run_c12b_preflight import check_collision_assets


def varint(number):
    out = bytearray()
    while number >= 128:
        out.append((number & 127) | 128)
        number >>= 7
    out.append(number)
    return bytes(out)


def message(field, data):
    return varint((field << 3) | 2) + varint(len(data)) + data


def response(data, error=0):
    return (message(1, b"\x08\x00\x10\x00\x18\x00") +
            message(2, b"\x08\x01") + message(3, b"\x08" + varint(error)) + message(4, data))


class ReadOnlyHardwareTests(unittest.TestCase):
    def test_mutating_rpc_is_rejected_before_network(self):
        web = hardware.ReadOnlyWeb("http://10.27.1.254:5613")
        with patch.object(web, "_request") as request:
            for command in ("/rpc/controller/servoOn", "/rpc/motion_control/axis_group/enterTrajectoryControl",
                            "/rpc/motion_control/axis_group/setCurrentJoint"):
                with self.assertRaises(ValueError):
                    web.rpc(command)
            with self.assertRaises(ValueError):
                web.page("/utils?cmd=clear_system_cache")
            request.assert_not_called()

    def test_web_origin_rejects_credentials_and_non_origins(self):
        for url in ("http://user:password@10.27.1.2:80", "https://10.27.1.2:80",
                    "http://10.27.1.2", "http://10.27.1.2:80/path", "http://example.org:80"):
            with self.assertRaises(ValueError):
                hardware.ReadOnlyWeb(url)

    def test_actual_parameter_capture_decodes_bytes_as_numbers(self):
        data = (ROOT / "tests/fixtures/agilebot_c12b_motion_parameters.bin").read_bytes()
        parameters = hardware.decode_parameters(data[4:])
        values = {row["name"]: row["value"] for row in parameters}
        self.assertAlmostEqual(values["axis1 - omega max"], math.radians(120))
        self.assertEqual(values["axis3 - alpha max"], 8)
        self.assertEqual(values["axis6 - beta max dec"], 100)
        self.assertEqual(values["trajectory fifo size"], 200)
        self.assertIsInstance(values["inverse dynamics check"], bool)

    def test_header_and_controller_errors_are_not_valid_data(self):
        with self.assertRaises(ValueError):
            hardware.decode_parameters(response(b"", error=1))
        bad_header = message(1, b"\x08\x00\x10\x00\x18\x01")
        with self.assertRaises(ValueError):
            hardware.rpc_data(bad_header + message(3, b"\x08\x00") + message(4, b""))

    def test_rpc_table_ambiguity_is_rejected(self):
        entry = (message(1, b"/rpc/param_manager/getParamInfoList") + b"\x10\x01" +
                 message(3, b"RequestMessageType.Int32") + message(4, b"ResponseMessageType.Uint64_ParamInfoList"))
        self.assertEqual(len(hardware.decode_rpc_table(response(message(1, entry)))), 1)
        with self.assertRaises(ValueError):
            hardware.decode_rpc_table(response(message(1, entry) * 2))

    def test_truncation_and_invalid_tags_do_not_parse(self):
        for value in (b"\x00", b"\x0a\x04\x00", b"\x80" * 11, b"\x09\x00", b"\x0f"):
            with self.assertRaises(ValueError):
                hardware.proto_fields(value)

    def test_jerk_box_respects_all_three_phases(self):
        data = (ROOT / "tests/fixtures/agilebot_c12b_motion_parameters.bin").read_bytes()
        parameters = hardware.decode_parameters(data[4:])
        for row in parameters:
            if row["name"] == "axis1 - beta max running":
                row["value"] = 12.5
        user = {"negative_list": [{"data": -180, "unit": "deg"}] * 6,
                "positive_list": [{"data": 180, "unit": "deg"}] * 6}
        limits = hardware.normalized_limits(user, parameters)
        self.assertEqual(limits["jerk_max"][0], 12.5)
        self.assertAlmostEqual(limits["position_max"][0], math.pi)
        user["positive_list"] = [{"data": 180, "unit": "unknown"}] * 6
        with self.assertRaises(ValueError):
            hardware.normalized_limits(user, parameters)


class C12bModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = ROOT / "assets/robot_models/agilebot_c12b_v3"
        cls.manifest = json.loads((cls.folder / "source/manifest.json").read_text(encoding="utf-8-sig"))
        metadata = json.loads((cls.folder / "model_source.json").read_text())
        cls.profile = {"schema": "microimpc.agilebot-hardware.v1", "robot": {"robotModel": "GBT-C12B"},
                       "dh": metadata["dh"], "limits": metadata["limits"]}

    def test_exported_frames_match_all_recorded_controller_fk(self):
        import numpy as np
        report = json.loads((self.folder / "fk_validation.json").read_text())
        self.assertGreaterEqual(len(report["poses"]), 32)
        for sample in report["poses"]:
            values = sample["controller_pose_mm_zyx_deg"]
            reference = model.pose(np.array(values[:3]) * .001, np.deg2rad(values[3:][::-1]))
            np.testing.assert_allclose(model.fk(self.manifest, sample["q_rad"]), reference, atol=1e-9, rtol=0)

    def test_different_controller_dh_cannot_reuse_nominal_mesh_frames(self):
        import copy
        model.validate_manifest(self.profile, self.manifest)
        changed = copy.deepcopy(self.profile)
        changed["dh"][2][1] += .1
        with self.assertRaises(ValueError):
            model.validate_manifest(changed, self.manifest)

    def test_obj_export_converts_mm_to_m_and_does_not_fetch_materials(self):
        import numpy as np
        raw = b"mtllib ignored.mtl\nv 0 0 0\nv 1000 0 0\nv 0 1000 0\nf 1/1 2/2 3/3\n"
        vertices, faces = model.obj_triangles(raw)
        np.testing.assert_equal(vertices[1], [1, 0, 0])
        stl = model.binary_stl(vertices, faces)
        self.assertEqual(len(stl), 134)
        self.assertEqual(struct.unpack("<I", stl[80:84])[0], 1)
        with self.assertRaises(ValueError):
            model.obj_triangles(b"v 0 0 0\nf 1 2 3\n")

    def test_native_proof_and_collision_assets_match_device_model(self):
        profile = json.loads((self.folder / "source/hardware_profile.json").read_text())
        self.assertTrue(check_model(profile, self.folder / "robot_link.urdf")["limits_within_controller"])
        report = check_collision_assets(self.folder)
        self.assertEqual(report["bodies"], 7)
        self.assertFalse(report["physical_geometry_validated"])
        self.assertIsNone(report["outward_bound_to_visual_solid_m"])

    def test_c12a_assets_cannot_be_used_with_c12b_cabinet(self):
        profile = json.loads((self.folder / "source/hardware_profile.json").read_text())
        c12a = ROOT / "assets/machine_2042522135246671872/device_2042522135309586432/robot_link.urdf"
        with self.assertRaisesRegex(ValueError, "does not match URDF"):
            check_model(profile, c12a)

    def test_changed_limits_and_dh_reject_before_transport(self):
        import copy
        profile = json.loads((self.folder / "source/hardware_profile.json").read_text())
        for field in ("velocity_max", "acceleration_max", "jerk_max"):
            changed = copy.deepcopy(profile)
            changed["limits"][field][0] *= .5
            with self.assertRaisesRegex(ValueError, "exceeds cabinet limit"):
                check_model(changed, self.folder / "robot_link.urdf")
        changed = copy.deepcopy(profile)
        changed["dh"][2][1] += .1
        with self.assertRaisesRegex(ValueError, "DH changed"):
            check_model(changed, self.folder / "robot_link.urdf")

    def test_controller_version_change_needs_native_revalidation(self):
        profile = json.loads((self.folder / "source/hardware_profile.json").read_text())
        profile["controller_version"] = "another-version"
        with self.assertRaisesRegex(ValueError, "version changed"):
            check_model(profile, self.folder / "robot_link.urdf")

    def test_live_session_capture_only_populates_profile_after_model_matches(self):
        profile = json.loads((self.folder / "source/hardware_profile.json").read_text())
        session = {"controller_ip": "10.27.1.2", "controller_web_origin": "http://10.27.1.254:5613"}
        with tempfile.TemporaryDirectory() as temporary, patch.object(hardware, "inspect", return_value=profile):
            file = Path(temporary) / "profile.json"
            capture_for_session(session, self.folder / "robot_link.urdf", file)
            self.assertEqual(session["hardware_profile_path"], str(file))
            self.assertEqual(json.loads(file.read_text()), profile)


if __name__ == "__main__":
    unittest.main()
