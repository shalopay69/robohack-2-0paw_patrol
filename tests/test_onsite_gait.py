import math
import unittest

import numpy as np

from onsite.gait_driver import GaitTargets, operator_velocity


class ZeroPolicy:
    def action(self, observation):
        return np.zeros(12)


class OnsiteGaitTests(unittest.TestCase):
    def setUp(self):
        self.q = np.tile([0.0, 0.8, -2.0], 4)
        self.dq = np.zeros(12)
        self.quat = [1.0, 0.0, 0.0, 0.0]
        self.targets = GaitTargets(ZeroPolicy(), np.full(12, -3.0), np.full(12, 3.0))

    def target(self, t, velocity, q=None):
        return self.targets.target(self.q if q is None else q, self.dq, self.quat, velocity, t)

    def test_first_target_matches_fresh_measured_pose(self):
        np.testing.assert_array_equal(self.target(1.0, (0.4, 0.0, 0.0)), self.q)

    def test_slew_is_relative_to_last_transmitted_target(self):
        self.targets.sent(self.target(1.0, (0.0, 0.0, 0.0)), 1.0)
        self.target(1.01, (0.4, 0.0, 0.0))
        after_gap = self.target(1.8, (0.4, 0.0, 0.0))
        self.assertGreater(float(np.max(np.abs(after_gap - self.q))), 0.0)
        self.assertLessEqual(float(np.max(np.abs(after_gap - self.q))), math.radians(5.0))

    def test_rejects_bad_measurements_without_correcting_towards_a_limit(self):
        for value in (float("nan"), 4.0):
            q = self.q.copy()
            q[0] = value
            with self.assertRaises(ValueError):
                self.target(1.0, (0.0, 0.0, 0.0), q)

    def test_rejects_excessive_measured_error_after_start(self):
        self.targets.sent(self.target(1.0, (0.0, 0.0, 0.0)), 1.0)
        q = self.q.copy()
        q[0] = 0.8
        with self.assertRaisesRegex(ValueError, "tracking"):
            self.target(1.02, (0.0, 0.0, 0.0), q)

    def test_accepts_the_three_course_commands(self):
        for velocity in ((0.4, 0.0, 0.0), (0.0, 0.0, 0.6), (0.56, 0.0, 0.16)):
            self.assertEqual(operator_velocity(*velocity), velocity)
        with self.assertRaises(ValueError):
            operator_velocity(0.7, 0.0, 0.0)
        with self.assertRaises(ValueError):
            operator_velocity(0.4, 0.1, 0.0)


if __name__ == "__main__":
    unittest.main()
