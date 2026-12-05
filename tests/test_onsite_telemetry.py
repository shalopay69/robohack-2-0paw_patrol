import unittest
from types import SimpleNamespace as NS

from onsite.telemetry import fill_messages


class TelemetryConversionTests(unittest.TestCase):
    def setUp(self):
        self.state = NS(motorState=[NS(q=i/10, dq=i, tauEst=-i) for i in range(20)],
                        imu=NS(quaternion=[0.5]*4, gyroscope=[1, 2, 3], accelerometer=[4, 5, 6]))
        self.joints = NS(header=NS())
        self.imu = NS(header=NS(), orientation=NS(), angular_velocity=NS(), linear_acceleration=NS())

    def test_publishes_first_twelve_motors_and_common_stamp(self):
        self.state.imu.quaternion = [0.8, 0, 0.6, 0]
        fill_messages(self.state, self.joints, self.imu, 42, "imu_link")
        self.assertEqual(self.joints.position, [i / 10 for i in range(12)])
        self.assertEqual(self.joints.name[3], "FL_hip_joint")
        self.assertEqual(self.joints.effort[-1], -11.0)
        self.assertEqual(vars(self.imu.orientation), dict(x=0.0, y=0.6, z=0.0, w=0.8))
        self.assertEqual(self.imu.header.stamp, self.joints.header.stamp)
        self.assertEqual(self.imu.angular_velocity.z, 3.0)
        self.assertEqual(self.imu.linear_acceleration.x, 4.0)

    def test_invalid_quaternion_or_short_frame(self):
        self.state.imu.quaternion = [0]*4
        with self.assertRaises(ValueError):
            fill_messages(self.state, self.joints, self.imu, 42, "imu_link")
        self.state.motorState = []
        with self.assertRaises(ValueError):
            fill_messages(self.state, self.joints, self.imu, 42, "imu_link")
