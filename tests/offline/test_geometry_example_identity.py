import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from geometry_example_identity import verify_example_inputs


class ExampleGeometryIdentity(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name)/'example.py'
        self.manifest = {'start_q_rad': [0]*6, 'goal_q_rad': [1]*6, 'safe_distance_m': .03}

    def write(self, tail='', start='[0]*6', goal='[1]*6', safe='.03'):
        # Use literals, as required by the asset pipeline.
        self.path.write_text('START = '+str([0]*6)+'\nGOAL = '+str([1]*6)+'\nSAFE = '+safe+'\n'+tail)

    def test_sender_changes_do_not_redefine_collision_geometry(self):
        self.write('verify_micro_trajectory = True\nsegment_wall_budget_s = 0\n')
        verify_example_inputs(self.path, self.manifest)

    def test_safe_distance_change_rejects(self):
        self.write(safe='.02')
        with self.assertRaisesRegex(ValueError, 'SAFE'):
            verify_example_inputs(self.path, self.manifest)

    def test_changed_joint_geometry_inputs_reject(self):
        self.write()
        self.path.write_text(self.path.read_text().replace('GOAL = [1,', 'GOAL = [2,'))
        with self.assertRaisesRegex(ValueError, 'GOAL'):
            verify_example_inputs(self.path, self.manifest)

    def test_boolean_clearance_rejects(self):
        self.write(safe='True')
        with self.assertRaisesRegex(ValueError, 'SAFE'):
            verify_example_inputs(self.path, self.manifest)


if __name__ == '__main__':
    unittest.main()
