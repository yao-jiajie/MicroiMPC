"""Profile argument validation and owned native-process cancellation, no sockets."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO/'tools'))
from run_optimized_realtime import run_native


class RealtimeProfileLauncher(unittest.TestCase):
    def test_rebuild_does_not_write_through_a_frozen_prefix_link(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary);build=folder/'build';frozen=folder/'frozen'
            build.mkdir();frozen.mkdir();(build/'product-install').symlink_to(frozen,target_is_directory=True)
            result=subprocess.run(['bash',str(REPO/'tools/build_optimized_realtime.sh'),str(build)],
                                  capture_output=True,text=True,timeout=10)
            self.assertEqual(result.returncode,2)
            self.assertIn('frozen prefix',result.stderr)
            self.assertEqual(list(frozen.iterdir()),[])
            self.assertFalse((build/'product-build').exists())

    def test_incompatible_profile_arguments_reject_before_build_or_session_access(self):
        for option, value in [('--query-workers','7'),('--qp-primal-check-after','0'),
                              ('--geometry-projection-iterations','0'),('--qp-max-iterations','7')]:
            with self.subTest(option=option):
                result = subprocess.run([sys.executable,str(REPO/'tools/run_optimized_realtime.py'),
                    '--session','nonexistent-session.json','--profile','low-latency',option,value],
                    capture_output=True,text=True,timeout=10)
                self.assertEqual(result.returncode,2)
                self.assertIn('low-latency requires',result.stderr)

    def test_native_exit_status_is_preserved(self):
        self.assertEqual(run_native([sys.executable,'-c','raise SystemExit(7)'],REPO),
                         {'returncode':7,'cancelled':False,'forced_termination':False})

    def cancellation_case(self, ignore=False):
        with tempfile.TemporaryDirectory() as temporary:
            folder=Path(temporary)
            grand=folder/'grand.py'
            grand.write_text('''import signal,time
from pathlib import Path
stopped=False
def stop(*args):
 global stopped
 stopped=True
signal.signal(signal.SIGINT,stop)
Path(__file__).with_suffix('.ready').write_text('ready')
while not stopped: time.sleep(.005)
Path(__file__).with_suffix('.stopped').write_text('stopped')
''')
            child=folder/'child.py'
            child.write_text('''import os,signal,subprocess,sys,time
from pathlib import Path
folder=Path(__file__).parent
stopped=False
def stop(*args):
 global stopped
 stopped=True
signal.signal(signal.SIGINT,signal.SIG_IGN if sys.argv[1]=='ignore' else stop)
(folder/'child.pid').write_text(str(os.getpid()))
grand=None
if sys.argv[1]!='ignore':
 grand=subprocess.Popen([sys.executable,str(folder/'grand.py')])
 while not (folder/'grand.ready').exists():time.sleep(.005)
(folder/'ready').write_text('ready')
while not stopped:time.sleep(.005)
if grand:grand.wait(timeout=3)
(folder/'child.stopped').write_text('stopped')
''')
            parent=folder/'parent.py'
            parent.write_text('''import json,sys
from pathlib import Path
sys.path.insert(0,sys.argv[1])
from run_optimized_realtime import run_native
folder=Path(__file__).parent
result=run_native([sys.executable,str(folder/'child.py'),sys.argv[2]],folder)
(folder/'result.json').write_text(json.dumps(result))
''')
            process=subprocess.Popen([sys.executable,str(parent),str(REPO/'tools'),'ignore' if ignore else 'normal'],
                                     start_new_session=True)
            child_pid=None
            try:
                until=time.monotonic()+10
                while not (folder/'ready').exists() and process.poll() is None and time.monotonic()<until:
                    time.sleep(.01)
                self.assertTrue((folder/'ready').exists())
                child_pid=int((folder/'child.pid').read_text())
                os.kill(process.pid,signal.SIGINT)
                self.assertEqual(process.wait(timeout=12),0)
                report=json.loads((folder/'result.json').read_text())
                self.assertEqual(report['returncode'],130)
                self.assertTrue(report['cancelled'])
                self.assertEqual(report['forced_termination'],ignore)
                self.assertFalse(Path('/proc',str(child_pid)).exists())
                if not ignore:
                    self.assertTrue((folder/'grand.stopped').exists())
                    self.assertTrue((folder/'child.stopped').exists())
            finally:
                if process.poll() is None:
                    process.kill();process.wait()
                if child_pid is not None:
                    try:os.killpg(child_pid,signal.SIGKILL)
                    except ProcessLookupError:pass

    def test_cancel_reaches_the_owned_sender_and_its_child(self):
        self.cancellation_case()

    def test_unresponsive_sender_is_reaped_and_reported_as_forced(self):
        self.cancellation_case(ignore=True)


if __name__=='__main__':
    unittest.main()
