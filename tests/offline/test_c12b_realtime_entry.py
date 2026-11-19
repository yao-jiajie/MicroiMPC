"""C12B entry keeps inspection/recording separate from explicit hardware send."""
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("c12b_entry_test", ROOT / "example/python/c12b_realtime.py")
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)


class C12bEntryTests(unittest.TestCase):
    def test_default_only_inspects_and_never_constructs_sender(self):
        with patch.object(entry.subprocess, "call", return_value=0) as inspect, patch.object(entry, "configured_entry") as sender:
            self.assertEqual(entry.main([]), 0)
            sender.assert_not_called()
            command = inspect.call_args.args[0]
            self.assertTrue(any(str(item).endswith("run_c12b_preflight.py") for item in command))

    def test_send_without_real_start_is_rejected_before_launch(self):
        import sys
        sys.path.insert(0, str(ROOT / "tools"))
        import run_optimized_realtime as launcher
        with patch.object(entry, "START", None), patch.object(launcher, "main") as native:
            with self.assertRaisesRegex(ValueError, "START"):
                entry.main(["--mode", "send"])
            native.assert_not_called()

    def test_recording_cannot_invent_command_time_or_open_hardware(self):
        with patch.object(entry, "START", [0.] * 6), patch.object(entry, "GOALS", [[0.] * 6]):
            session = entry.configured_entry().make_session(recording=True)
        self.assertEqual(session["transport"], "recording")
        self.assertEqual(session["controller_ip"], "")
        self.assertIsNone(session["initial_command_unix_s"])
        self.assertIsNone(session["model_identity"])

    def test_offline_option_cannot_disable_the_hardware_read(self):
        with patch.object(entry, "configured_entry") as sender:
            with self.assertRaises(SystemExit) as error:
                entry.main(["--mode", "send", "--offline"])
            self.assertEqual(error.exception.code, 2)
            sender.assert_not_called()


if __name__ == "__main__":
    unittest.main()
