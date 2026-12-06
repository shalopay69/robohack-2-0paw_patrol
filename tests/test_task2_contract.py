import math
import unittest

from onsite.task2_contract import BAG_TOPICS, CAMERA_TOPICS, MotionWatchdog


class Task2ContractTest(unittest.TestCase):
    def test_recording_covers_all_cameras_and_navigation_topics(self):
        self.assertEqual(len(CAMERA_TOPICS), 3)
        self.assertEqual(len(set(BAG_TOPICS)), len(BAG_TOPICS))
        self.assertTrue(set(CAMERA_TOPICS) <= set(BAG_TOPICS))
        self.assertTrue({'/scan', '/map', '/tf_static', '/cmd_vel', '/aruco/unique_ids'} <= set(BAG_TOPICS))

    def test_motion_requires_fresh_command_scan_and_high_state(self):
        guard = MotionWatchdog()
        guard.command((0.2, 0.0, 0.1), 1.0)
        guard.scan_at = 1.0
        self.assertEqual(guard.velocity(1.0), (0.0, 0.0, 0.0))
        guard.state_at = 1.0
        self.assertEqual(guard.velocity(1.1), (0.2, 0.0, 0.1))
        self.assertEqual(guard.velocity(0.9), (0.0, 0.0, 0.0))
        self.assertEqual(guard.velocity(1.4), (0.0, 0.0, 0.0))
        guard.command((0.2, 0.0, 0.1), 1.6)
        guard.state_at = 1.6
        self.assertEqual(guard.velocity(1.6), (0.0, 0.0, 0.0))

    def test_bounded_commands_and_invalid_command_stop(self):
        guard = MotionWatchdog()
        guard.scan_at = guard.state_at = 2.0
        guard.command((1.0, -1.0, 1.0), 2.0)
        self.assertEqual(guard.velocity(2.0), (0.30, -0.15, 0.50))
        guard.command((math.nan, 0.0, 0.0), 2.01)
        self.assertEqual(guard.velocity(2.01), (0.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
