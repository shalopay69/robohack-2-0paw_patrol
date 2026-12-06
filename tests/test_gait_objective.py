import math
import unittest

from training.gait_objective import GaitObjective
from training.onsite_course import run


class GaitObjectiveTests(unittest.TestCase):
    def test_course_rejects_commands_outside_the_onsite_constraints_before_loading_model(self):
        for commands in ({'turn_rate': 0.7}, {'arc_yaw_rate': 0.0}, {'arc_speed': 0.2}):
            with self.subTest(commands=commands), self.assertRaises(ValueError):
                run(None, None, 4700, **commands)

    def test_turn_rewards_rotation_and_penalizes_drift_from_start(self):
        trial = GaitObjective(0.0, 0.4, (0.0, 0.0), 0.0)
        on_spot = trial.score((0.0, 0.0), 1.0, (0.0, 0.0), 0.4, 1.0, False)
        drifting = trial.score((0.3, 0.0), 1.0, (0.12, 0.0), 0.4, 1.0, False)
        stalled = trial.score((0.0, 0.0), 1.0, (0.0, 0.0), 0.0, 1.0, False)
        self.assertGreater(on_spot, drifting)
        self.assertGreater(on_spot, stalled)

    def test_arc_rewards_tangent_motion_on_circle_in_world_coordinates(self):
        trial = GaitObjective(0.35, 0.1, (0.0, 0.0), 0.0)
        on_circle = trial.score((3.5, 3.5), math.pi / 2, (0.0, 0.35), 0.1, 1.0, False)
        off_circle = trial.score((4.5, 3.5), math.pi / 2, (0.0, 0.35), 0.1, 1.0, False)
        sideways = trial.score((3.5, 3.5), math.pi / 2, (0.35, 0.0), 0.1, 1.0, False)
        outward = trial.score((3.5, 3.5), 0.0, (0.35, 0.0), 0.1, 1.0, False)
        self.assertGreater(on_circle, off_circle)
        self.assertGreater(on_circle, sideways)
        self.assertGreater(on_circle, outward)

    def test_motion_window_measures_rotation_across_heading_wrap(self):
        trial = GaitObjective(0.0, 0.4, (0.0, 0.0), 3.1)
        self.assertIsNone(trial.motion(0.0, (0.0, 0.0), 3.1, 0.25))
        vx, vy, omega = trial.motion(0.2, (0.04, -0.02), 3.2 - math.tau, 0.25)
        self.assertAlmostEqual(vx, 0.2)
        self.assertAlmostEqual(vy, -0.1)
        self.assertAlmostEqual(omega, 0.5)

    def test_straight_rewards_tracking_centerline_and_staying_upright(self):
        trial = GaitObjective(0.4, 0.0, (1.0, 1.0), math.pi / 2)
        centered = trial.score((1.0, 3.0), math.pi / 2, (0.0, 0.4), 0.0, 1.0, False)
        off_center = trial.score((1.5, 3.0), math.pi / 2, (0.0, 0.4), 0.0, 1.0, False)
        fallen = trial.score((1.0, 3.0), math.pi / 2, (0.0, 0.4), 0.0, 0.4, True)
        self.assertGreater(centered, off_center)
        self.assertGreater(centered, fallen)


if __name__ == '__main__':
    unittest.main()
