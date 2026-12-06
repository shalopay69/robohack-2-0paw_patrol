"""Task 1 gait on Go1 using the checked FreeDog low-level transport."""
import argparse
import json
import math
import os
from pathlib import Path
import time

import numpy as np

from t3_policy import ObservationHistory, POLICY_PERIOD, WalkingPolicy, joint_targets


MAX_STEP = math.radians(5.0) - 1e-6
MAX_RATE = MAX_STEP / 0.01
MAX_TRACKING_ERROR = math.radians(25.0)
VELOCITY_TIMEOUT = 0.5
START_RAMP = 1.0
ZERO = (0.0, 0.0, 0.0)


def operator_velocity(forward, lateral, yaw_rate):
    if not all(map(math.isfinite, (forward, lateral, yaw_rate))) or lateral != 0:
        raise ValueError("Task 1 requires finite forward and yaw commands and zero lateral speed")
    if forward != 0 and not 0.1 <= forward <= 0.6:
        raise ValueError("Forward speed must be zero or 0.1–0.6 m/s")
    if yaw_rate != 0 and not 0.1 <= abs(yaw_rate) <= 0.6:
        raise ValueError("Yaw rate magnitude must be zero or 0.1–0.6 rad/s")
    if forward and yaw_rate and not 3.0 <= forward / abs(yaw_rate) <= 4.0:
        raise ValueError("Combined commands must give a radius of 3–4 m")
    return forward, lateral, yaw_rate


class GaitTargets:
    def __init__(self, policy, lower, upper):
        self.policy = policy
        self.lower, self.upper = np.asarray(lower), np.asarray(upper)
        self.hold = None
        self.last_target = None
        self.last_sent_at = None
        self.motion_start = None
        self.motion_origin = None
        self.yaw_reference = None
        self.next_inference = None
        self.history = ObservationHistory()
        self.action = np.zeros(12)

    def sent(self, target, sent_at):
        self.last_target = target.copy()
        self.last_sent_at = sent_at

    def target(self, q, dq, quaternion, velocity, now):
        q, dq, quaternion = map(np.asarray, (q, dq, quaternion))
        if q.shape != (12,) or dq.shape != (12,) or quaternion.shape != (4,):
            raise ValueError("Expected twelve joints and one IMU quaternion")
        norm = np.linalg.norm(quaternion)
        if not (np.isfinite(q).all() and np.isfinite(dq).all() and 0.9 <= norm <= 1.1):
            raise ValueError("Invalid measured joints or IMU")
        if np.any(q < self.lower) or np.any(q > self.upper):
            raise ValueError("Measured pose is outside the collision model joint limits")
        if self.last_target is None:
            self.hold = q.copy()
            return self.hold.copy()

        if not any(velocity):
            if self.motion_start is not None:
                self.hold = q.copy()
                self.motion_start = self.yaw_reference = self.next_inference = None
            goal = self.hold
        else:
            if self.motion_start is None:
                self.motion_start = now
                self.motion_origin = self.last_target.copy()
                self.history = ObservationHistory()
                self.action.fill(0)
            if self.next_inference is None or now >= self.next_inference:
                forward, lateral, yaw_rate = velocity
                if forward and not yaw_rate:
                    w, x, y, z = quaternion / norm
                    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
                    if self.yaw_reference is None:
                        self.yaw_reference = yaw
                    error = math.remainder(self.yaw_reference - yaw, math.tau)
                    yaw_rate = float(np.clip(3.0 * error, -0.5, 0.5))
                else:
                    self.yaw_reference = None
                observation = self.history.append(q, dq, quaternion, (forward, lateral, yaw_rate), self.action)
                self.action = np.asarray(self.policy.action(observation))
                if self.action.shape != (12,) or not np.isfinite(self.action).all():
                    raise ValueError("Invalid policy action")
                self.action = np.clip(self.action, -10.0, 10.0)
                self.next_inference = now + POLICY_PERIOD
            target = np.clip(joint_targets(self.action), self.lower, self.upper)
            blend = min(1.0, (now - self.motion_start) / START_RAMP)
            goal = self.motion_origin + blend * (target - self.motion_origin)

        step = min(MAX_STEP, MAX_RATE * max(0.0, now - self.last_sent_at))
        target = self.last_target + np.clip(goal - self.last_target, -step, step)
        if np.max(np.abs(target - q)) > MAX_TRACKING_ERROR:
            raise ValueError("Excessive tracking error between measured joints and the command")
        return target


def collision_model(path):
    from t2_safety import CollisionChecker

    class Go1Collision(CollisionChecker):
        available = True

        def check_path(self, start, target):
            return self.is_transition_safe(np.asarray(start), np.asarray(target))

    return Go1Collision(path)


def measured_state(state):
    motors = state.motorState[:12]
    return ([motor.q for motor in motors], [motor.dq for motor in motors], state.imu.quaternion)


def run_live(args, targets, collision):
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState
    from ucl.complex import motorCmd
    from ucl.go1 import Go1Client, SendResult
    from ucl.unitree_safety import Rejected

    from low_startup import wait_for_low_state
    from onsite.telemetry import fill_messages

    settings = json.loads(args.config.read_text(encoding="utf-8"))
    settings["local"], settings["peer"] = tuple(settings["local"]), tuple(settings["peer"])
    command, command_at = ZERO, float("-inf")
    armed = False

    def set_velocity(message):
        nonlocal command, command_at, armed
        now = time.monotonic()
        if now - command_at > VELOCITY_TIMEOUT:
            armed = False
        try:
            velocity = operator_velocity(message.linear.x, message.linear.y, message.angular.z)
        except ValueError as error:
            node.get_logger().warning(str(error))
            command, armed = ZERO, False
            return
        if velocity == ZERO:
            armed = True
        command, command_at = (velocity if armed else ZERO), now

    sent = 0
    rclpy.init(args=[])
    node = rclpy.create_node("go1_onsite_gait")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    joints_out = node.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
    imu_out = node.create_publisher(Imu, "/imu/data", qos_profile_sensor_data)
    if args.walk:
        node.create_subscription(Twist, "/cmd_vel", set_velocity, qos_profile_sensor_data)
    try:
        with Go1Client(**settings, collision=collision) as go1:
            state = wait_for_low_state(go1, request_telemetry=args.request_telemetry, timeout=10.0)
            first = last_fresh = time.monotonic()
            last_tick, next_publish = None, first
            while rclpy.ok():
                now = time.monotonic()
                if now - first >= args.seconds:
                    break
                if state is not None and state.tick != last_tick:
                    last_tick, last_fresh = state.tick, now
                    velocity = command if now - command_at <= VELOCITY_TIMEOUT else ZERO
                    q, dq, quat = measured_state(state)
                    target = targets.target(q, dq, quat, velocity, now)
                    commands = [motorCmd(mode=10, q=float(value), Kp=20.0 if args.walk else 5.0, Kd=0.5)
                                for value in target]
                    try:
                        result = go1.send_safe(commands, command_at=now)
                    except Rejected as error:
                        # The SDK may already have consumed this tick in its own receive poll.
                        if str(error) != "duplicate or out-of-order telemetry":
                            raise
                    else:
                        if result is SendResult.POWER_TRIPPED:
                            raise Rejected("Unitree PowerProtect latched")
                        targets.sent(target, now)
                        sent += 1
                        if now >= next_publish:
                            joints, imu = JointState(), Imu()
                            fill_messages(state, joints, imu, node.get_clock().now().to_msg(), "imu_link")
                            joints_out.publish(joints)
                            imu_out.publish(imu)
                            next_publish = now + POLICY_PERIOD
                elif now - last_fresh > settings["state_timeout"]:
                    raise TimeoutError("Go1 LowState stopped arriving")
                executor.spin_once(timeout_sec=0.001)
                state = go1.read_telemetry()
    finally:
        print(json.dumps({"commands_sent": sent, "mode": "walk" if args.walk else "hold"}), flush=True)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    if not sent:
        raise ValueError("No guarded command was sent")


def run_replay(bag, targets, collision):
    from onsite.replay import samples
    from onsite.telemetry import JOINTS

    frames, max_first_delta = 0, None
    for stamp, joints, imu in samples(bag, "sqlite3"):
        order = [joints.name.index(name) for name in JOINTS]
        q, dq = (np.asarray(values)[order] for values in (joints.position, joints.velocity))
        orientation = imu.orientation
        target = targets.target(q, dq, (orientation.w, orientation.x, orientation.y, orientation.z),
                                (0.4, 0.0, 0.0), stamp / 1e9)
        if not collision.check_path(q, target):
            raise ValueError("Collision model rejected the transition from the measured pose")
        if frames == 0:
            max_first_delta = float(np.max(np.abs(q - target)))
        targets.sent(target, stamp / 1e9)
        frames += 1
    if not frames:
        raise ValueError("No synchronized joint/IMU frames")
    print(json.dumps({"checked_frames": frames, "first_target_delta_rad": max_first_delta}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--replay", type=Path)
    source.add_argument("--config", type=Path)
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--seconds", type=float)
    parser.add_argument("--enable-motion", action="store_true")
    parser.add_argument("--request-telemetry", action="store_true")
    parser.add_argument("--walk", action="store_true", help="Accept operator /cmd_vel after a zero command")
    args = parser.parse_args()
    if args.config:
        if not args.enable_motion or args.seconds is None or not math.isfinite(args.seconds) or args.seconds <= 0:
            parser.error("Live mode requires --enable-motion and finite positive --seconds")
        domain = os.environ.get("ROS_DOMAIN_ID", "")
        if not domain.isascii() or not domain.isdigit() or not 0 <= int(domain) <= 232:
            parser.error("Set the team's ROS_DOMAIN_ID")
    elif args.enable_motion or args.request_telemetry or args.walk:
        parser.error("Motion options require a live --config")

    collision = collision_model(args.model)
    targets = GaitTargets(WalkingPolicy(args.weights), collision.lower, collision.upper)
    try:
        if args.replay:
            run_replay(args.replay, targets, collision)
        else:
            run_live(args, targets, collision)
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
