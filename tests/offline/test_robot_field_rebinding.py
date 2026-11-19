"""A robot replacement must not change the field's static geometry/poses."""
import copy
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import bind_environment_bspline as binding


class RobotFieldRebindingTests(unittest.TestCase):
    def test_robot_replacement_accepts_same_static_snapshot_and_rejects_drift(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / "shared").mkdir()
            (root / "shared/robot_link.urdf").write_text("<robot name='fixed'/>")
            for name in ("source", "replacement"):
                (root / name).mkdir()
                (root / name / "device_fixed").symlink_to("../shared", target_is_directory=True)
            fixed = {"id": "fixed", "name": "static", "is_enabled": 2,
                     "file_property": {"path": "/robot_link.urdf"},
                     "parameters": {"coord_design_transformation": [0.] * 6}}
            before = {"devices": {"robot_arm": [{"id": "A"}], "obstacles": [fixed]}}
            after = copy.deepcopy(before)
            after["devices"]["robot_arm"] = [{"id": "B"}]
            source = root / "source/config.json"
            source.write_text(json.dumps(before))
            original = {"scene": "source/config.json", "scene_sha256": binding.sha(source),
                        "objects": [{"urdf": "source/device_fixed/robot_link.urdf"}]}
            model = {"arm_urdf_sha256": "a" * 64}
            def publish(config):
                scene = root / "replacement/config.json"
                scene.write_text(json.dumps(config))
                model["scene"] = {"scene": "replacement/config.json", "scene_sha256": binding.sha(scene)}
                (scene.parent / "binding_source.json").write_text(json.dumps({
                    "static_geometry_unchanged": True, "source_scene_sha256": original["scene_sha256"],
                    "scene_sha256": binding.sha(scene), "robot_urdf_sha256": model["arm_urdf_sha256"],
                    "static_device_ids": ["fixed"]}))
            publish(after)
            with patch.object(binding, "REPO", root):
                self.assertEqual(binding.verify_robot_scene(model, original), model["scene"])
                moved = copy.deepcopy(after)
                moved["devices"]["obstacles"][0]["parameters"]["coord_design_transformation"][0] = .0001
                publish(moved)
                with self.assertRaisesRegex(ValueError, "changed static geometry"):
                    binding.verify_robot_scene(model, original)
                disabled = copy.deepcopy(after)
                disabled["devices"]["obstacles"][0]["is_enabled"] = 1
                publish(disabled)
                with self.assertRaisesRegex(ValueError, "changed static geometry"):
                    binding.verify_robot_scene(model, original)


if __name__ == "__main__":
    unittest.main()
