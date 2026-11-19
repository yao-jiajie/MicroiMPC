"""Configuration entry preserves no-network routing, timestamps and native gates."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

REPO = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("optimized_realtime_example", REPO/"example/python/optimized_realtime.py")
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)
import run_optimized_realtime as launcher


class OptimizedRealtimeExampleTest(unittest.TestCase):
    def test_unconfigured_start_rejects_before_creating_files_or_launching(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(entry, "START", None), \
                patch.object(launcher, "main") as native:
            output = Path(tmp)/"absent"
            with self.assertRaisesRegex(ValueError, "START"):
                entry.main(["--output-dir", str(output)])
            self.assertFalse(output.exists())
            native.assert_not_called()

    def test_empty_ip_records_without_inventing_real_command_or_identity(self):
        with patch.object(entry, "START", [0.] * 6), patch.object(entry, "GOALS", [[.001] + [0.] * 5]), \
                patch.object(entry, "CONTROLLER_IP", ""), patch.object(entry, "INITIAL_COMMAND_UNIX_S", None):
            session = entry.make_session()
        self.assertEqual(session["transport"], "recording")
        self.assertIsNone(session["initial_command_unix_s"])
        self.assertIsNone(session["model_identity"])
        self.assertFalse(session["use_feedback"])
        self.assertEqual(session["queued_work_cap_s"], 0)
        self.assertTrue(all(session[key] is False for key in entry.HARDWARE_CONFIRMED))

    def test_force_recording_and_acquisition_time_are_preserved(self):
        with patch.object(entry, "START", [0.] * 6), patch.object(entry, "GOALS", [[0.] * 6]), \
                patch.object(entry, "CONTROLLER_IP", "192.0.2.1"), \
                patch.object(entry, "INITIAL_COMMAND_UNIX_S", 1234.5):
            self.assertEqual(entry.make_session()["transport"], "agilebot")
            session = entry.make_session(recording=True)
        self.assertEqual(session["transport"], "recording")
        self.assertEqual(session["controller_ip"], "")
        self.assertEqual(session["initial_command_unix_s"], 1234.5)

    def test_invalid_goals_and_missing_real_timestamp_never_launch(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(entry, "START", [0.] * 6), \
                patch.object(entry, "CONTROLLER_IP", "192.0.2.1"), \
                patch.object(entry, "INITIAL_COMMAND_UNIX_S", None), patch.object(launcher, "main") as native:
            for goals in ([], [[0.] * 5], [[float('nan')] + [0.] * 5], [[True] + [0.] * 5], [[0.] * 6]):
                with self.subTest(goals=goals), patch.object(entry, "GOALS", goals):
                    with self.assertRaises(ValueError): entry.main(["--output-dir", tmp])
            native.assert_not_called()

    def test_preflight_delegates_session_to_existing_launcher_and_restores_argv(self):
        original_argv = sys.argv
        with tempfile.TemporaryDirectory() as tmp, patch.object(entry, "START", [0.] * 6), \
                patch.object(entry, "GOALS", [[0.] * 6, [.001] + [0.] * 5]), \
                patch.object(entry, "CONTROLLER_IP", "192.0.2.1"), \
                patch.object(entry, "INITIAL_COMMAND_UNIX_S", None):
            captured = []
            def reject():
                captured.extend(sys.argv)
                raise ValueError("operator model identity mismatch")
            with patch.object(launcher, "main", side_effect=reject) as native:
                with self.assertRaisesRegex(ValueError, "identity mismatch"):
                    entry.main(["--validate-only", "--profile", "baseline", "--output-dir", tmp])
            native.assert_called_once()
            session = json.loads((Path(tmp)/"input_session.json").read_text())
        self.assertIs(sys.argv, original_argv)
        self.assertIn("--validate-only", captured)
        self.assertEqual(captured[captured.index("--profile") + 1], "baseline")
        self.assertEqual(session["transport"], "agilebot")
        self.assertEqual(len(session["targets"]), 2)
        self.assertTrue(all(session[key] is False for key in entry.HARDWARE_CONFIRMED))


if __name__ == "__main__":
    unittest.main()
