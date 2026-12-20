import math
import unittest

from odji_vr_shim.axis_calibrate import (
    gravity_error_deg,
    mean_quat,
    rotation_angle_deg,
)
from odji_vr_shim.pose import quat_mul


class AxisCalibrationTests(unittest.TestCase):
    def test_gravity_consistency_for_resting_g2(self):
        half = math.radians(30.0) / 2.0
        q = (math.cos(half), 0.0, math.sin(half), 0.0)  # pitch 30 deg
        # Expected body gravity: inverse rotation of world (0,0,-1).
        rotated = quat_mul(
            quat_mul((q[0], -q[1], -q[2], -q[3]), (0.0, 0.0, 0.0, -1.0)), q
        )
        accel = rotated[1:4]
        self.assertLess(gravity_error_deg(q, accel), 1e-6)
        self.assertGreater(gravity_error_deg(q, (0.0, 0.0, 1.0)), 100.0)

    def test_rotation_angle_and_mean_quaternion(self):
        identity = (1.0, 0.0, 0.0, 0.0)
        half = math.radians(90.0) / 2.0
        yaw90 = (math.cos(half), 0.0, 0.0, math.sin(half))
        self.assertAlmostEqual(rotation_angle_deg(identity, yaw90), 90.0, places=5)
        mean = mean_quat([yaw90, (-yaw90[0], -yaw90[1], -yaw90[2], -yaw90[3])])
        self.assertAlmostEqual(abs(mean[3]), abs(yaw90[3]), places=6)
        with self.assertRaises(ValueError):
            mean_quat([])


if __name__ == "__main__":
    unittest.main()
