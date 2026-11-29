"""Loopback-only regression for cabinet ERR responses in the isolated client."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'example/python'))
sys.path.insert(0,str(ROOT/'tools'))
import c12b_comm_test as comm

try:
    import microi_mpc as codec
    HAVE_CODEC=hasattr(codec,'decode_trajectory_segment')
except ImportError:
    HAVE_CODEC=False

PROBE=ROOT/'build-deps/c12b-ack-replay/native/c12b_ack_error_test'


@unittest.skipUnless(PROBE.exists() and HAVE_CODEC,'requires isolated diagnostic build and codec')
class CabinetErrors(unittest.TestCase):
    def run_case(self,fault,binary=PROBE):
        from mock_agilebot_controller import MockAgilebotController
        server=MockAgilebotController(codec,fault=fault,fault_seq=2,fifo_size=3,tcp_no_delay=True).start()
        request=json.loads((ROOT/'example/python/output/c12b_comm_test/20261124_172113_242971/request.json').read_text())
        request.update(transport='mock',controller_ip='127.0.0.1',tcp_port=server.port,
                       command_source='offline_synthetic',start_source='offline-explicit')
        with tempfile.TemporaryDirectory() as temporary:
            out=Path(temporary);path=out/'request.json';path.write_text(json.dumps(request))
            run=subprocess.run([str(binary),str(path),str(out)],env=comm.runtime_environment(),
                               stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True,timeout=10)
            result=json.loads((out/'result.json').read_text())
            server.join()
        return run,result,server

    def test_frozen_client_masks_the_actual_error(self):
        run,result,server=self.run_case('controller_error',comm.BUILD/'agilebot_comm_test')
        self.assertNotEqual(run.returncode,0)
        self.assertIn('TCP closed',result['error'])
        self.assertNotIn('Error level triggered',result['error'])
        self.assertEqual(server.received_segments,3)

    def test_whole_split_and_coalesced_errors_keep_cabinet_text(self):
        for fault in ('controller_error','split_controller_error','coalesced_controller_error'):
            with self.subTest(fault=fault):
                run,result,server=self.run_case(fault)
                self.assertNotEqual(run.returncode,0)
                self.assertIn('cabinet response: ERR: Error level triggered',result['error'])
                self.assertEqual(result['motion_packets_sent'],0)
                self.assertEqual(result['ack_timeout_ms'],20)
                self.assertTrue(result['stop_requested'])
                self.assertEqual(server.received_segments,4 if fault.startswith('coalesced') else 3)
                if fault.startswith('coalesced'):
                    self.assertEqual(result['acknowledged_packets'],3)
                    self.assertTrue(result['stop_acknowledged'])

    def test_missing_wrong_and_late_acks_still_stop_without_retry(self):
        for fault in ('drop_ack','wrong_ack','late_ack'):
            with self.subTest(fault=fault):
                run,result,server=self.run_case(fault)
                self.assertNotEqual(run.returncode,0)
                self.assertEqual(result['sent_packets'],3)
                self.assertEqual(result['motion_packets_sent'],0)
                self.assertTrue(result['stop_requested'])
                self.assertTrue(result['stop_acknowledged'])
                self.assertEqual(server.stops,1)


if __name__=='__main__':unittest.main()
