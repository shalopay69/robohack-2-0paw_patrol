"""Reward for the straight, turn, and arc trials in the onsite gait task."""

import math
from collections import deque


def heading(quaternion):
    w, x, y, z = quaternion
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class GaitObjective:
    def __init__(self, speed, yaw_rate, start, start_yaw, *, window=0.0, yaw_weight=3.5,
                 radial_weight=3.0):
        self.speed = speed
        self.yaw_rate = yaw_rate
        self.start = tuple(start)
        self.window = window
        self.yaw_weight = yaw_weight
        self.radial_weight = radial_weight
        self.samples = deque()
        side_x, side_y = -math.sin(start_yaw), math.cos(start_yaw)
        self.start_left = (side_x, side_y)
        self.center = None
        if speed and yaw_rate:
            radius = speed / yaw_rate
            self.center = (start[0] + radius * side_x, start[1] + radius * side_y)
            self.radius = abs(radius)

    def score(self, position, yaw, velocity, measured_yaw_rate, upright, fell):
        vx, vy = velocity
        c, s = math.cos(yaw), math.sin(yaw)
        forward = c * vx + s * vy
        lateral = -s * vx + c * vy
        dx, dy = position[0] - self.start[0], position[1] - self.start[1]
        radial_speed = 0.0
        if self.center is not None:
            rx, ry = position[0] - self.center[0], position[1] - self.center[1]
            distance = math.hypot(rx, ry)
            path_error = abs(distance - self.radius)
            radial_speed = abs(rx * vx + ry * vy) / max(distance, 1e-6)
        elif self.speed == 0:
            path_error = math.hypot(dx, dy)
        else:
            path_error = abs(dx * self.start_left[0] + dy * self.start_left[1])

        # Linear errors keep a useful reward slope when the initial policy turns slowly.
        return (3.0 - 2.5 * abs(forward - self.speed) - 4.0 * abs(lateral) - self.radial_weight * radial_speed
                - self.yaw_weight * abs(measured_yaw_rate - self.yaw_rate)
                - 3.0 * path_error - 2.0 * (1.0 - upright) - 12.0 * fell)

    def motion(self, time, position, yaw, window):
        x, y = position
        self.samples.append((time, x, y, yaw))
        while len(self.samples) > 1 and self.samples[1][0] <= time - window:
            self.samples.popleft()
        start, start_x, start_y, start_yaw = self.samples[0]
        duration = time - start
        if duration <= 0.0:
            return None
        return ((x - start_x) / duration, (y - start_y) / duration,
                math.remainder(yaw - start_yaw, math.tau) / duration)

    def measure(self, env):
        quaternion = env.data.qpos[3:7]
        _, x, y, _ = quaternion
        yaw = heading(quaternion)
        position = env.data.qpos[:2]
        vx, vy = env.data.qvel[:2]
        omega = env.data.qvel[5]
        if self.window:
            measured = self.motion(env.data.time, position, yaw, self.window)
            if measured is not None:
                vx, vy, omega = measured
        return self.score(position, yaw, (vx, vy), omega, 1.0 - 2.0 * (x * x + y * y), env.fell)
