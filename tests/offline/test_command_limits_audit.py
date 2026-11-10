import copy
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools"))
from audit_command_limits import audit_command_limits


class CommandLimitsAuditTest(unittest.TestCase):
    def result(self,v,a,j):
        return {"joint_limits":{"dof":1,"q_min":[-10],"q_max":[10],"v_max":[10],"a_max":[10],"jerk_max":[10]},
                "control_period_s":1.0,"initial_state":{"q":[0.0],"v":[v],"a":[a]},"cycles":1,
                "trace":[{"q":[v+a/2+j/6],"v":[v+a+j/2],"a":[a+j],"jerk":[j]}]}

    def test_position_interior_and_linear_velocity_root_are_checked(self):
        result=self.result(2.0,-4.0,0.0)
        self.assertTrue(audit_command_limits(result)["passed"])
        result["joint_limits"]["q_max"]=[.4]
        # Both endpoints are zero, but the interior position reaches 0.5.
        with self.assertRaisesRegex(ValueError,"physical q violation"):audit_command_limits(result)

    def test_velocity_interior_and_acceleration_and_jerk_are_checked(self):
        result=self.result(0.0,3.0,-6.0)
        for key,maximum,kind in (("v_max",.5,"v"),("a_max",2.9,"a"),("jerk_max",5.9,"jerk")):
            bad=copy.deepcopy(result);bad["joint_limits"][key]=[maximum]
            with self.subTest(kind=kind),self.assertRaisesRegex(ValueError,"physical "+kind+" violation"):
                audit_command_limits(bad)

    def test_quadratic_velocity_root_zero_root_and_bad_data(self):
        for v,a,j in ((.12,-1.0,2.0),(0.0,0.0,2.0),(0.0,-1.0,2.0)):
            self.assertTrue(audit_command_limits(self.result(v,a,j))["passed"])
        for key,bound in (("q_max",.007),("q_min",-.05)):
            bad=self.result(.12,-1.0,2.0);bad["joint_limits"][key]=[bound]
            with self.subTest(key=key),self.assertRaisesRegex(ValueError,"physical q violation"):
                audit_command_limits(bad)
        for v,a,j in ((float("nan"),0.0,0.0),(0.0,0.0,float("inf"))):
            with self.assertRaises(ValueError):audit_command_limits(self.result(v,a,j))
        bad=self.result(.1,.2,.3);bad["trace"][0]["a"][0]+=.001
        with self.assertRaisesRegex(ValueError,"endpoint mismatch"):audit_command_limits(bad)


if __name__=="__main__":unittest.main()
