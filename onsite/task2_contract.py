"""ROS interfaces and motion freshness for the physical navigation run."""

from math import isfinite


CAMERA_TOPICS = (
    '/camera/color/image_raw/compressed',
    '/left_camera/image/compressed',
    '/right_camera/image/compressed',
)
BAG_TOPICS = (
    '/cmd_vel', '/goal_pose', '/initialpose', '/tf', '/tf_static', '/odom',
    '/imu/data', '/scan', '/map', '/amcl_pose', '/t5_nav2/plan',
    '/t5_nav2/local_costmap/costmap', '/t5_nav2/local_costmap/costmap_updates',
    '/t5_nav2/global_costmap/costmap', '/t5_nav2/global_costmap/costmap_updates',
    '/aruco/detections', '/aruco/unique_ids',
    *CAMERA_TOPICS,
)
STOP = (0.0, 0.0, 0.0)


class MotionWatchdog:
    def __init__(self):
        self.request = STOP
        self.command_at = self.state_at = self.scan_at = float('-inf')

    def command(self, values, now):
        self.command_at = now
        self.request = tuple(
            max(-limit, min(limit, value))
            for value, limit in zip(values, (0.30, 0.15, 0.50))
        ) if all(map(isfinite, values)) else STOP

    def velocity(self, now):
        if (0 <= now - self.command_at <= 0.30
                and 0 <= now - self.state_at <= 0.22
                and 0 <= now - self.scan_at <= 0.50):
            return self.request
        return STOP
