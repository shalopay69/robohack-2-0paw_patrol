"""Read fresh FreeDog LowState ticks and publish joints and IMU using ROS time."""
import argparse
import json
import math
import os
from pathlib import Path
import time


JOINTS = [f"{leg}_{joint}_joint" for leg in ("FR", "FL", "RR", "RL")
          for joint in ("hip", "thigh", "calf")]


def fill_messages(state, joints, imu, stamp, imu_frame):
    motors = state.motorState[:12]
    quat = state.imu.quaternion
    if len(motors) != 12 or len(quat) != 4:
        raise ValueError("Incomplete LowState")
    norm = math.sqrt(sum(v * v for v in quat))
    if not 0.9 <= norm <= 1.1:
        raise ValueError("Invalid IMU quaternion")
    joints.header.stamp = imu.header.stamp = stamp
    joints.name = JOINTS
    joints.position = [float(m.q) for m in motors]
    joints.velocity = [float(m.dq) for m in motors]
    joints.effort = [float(m.tauEst) for m in motors]
    imu.header.frame_id = imu_frame
    w, x, y, z = [v / norm for v in quat]
    imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = x, y, z, w
    imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = map(float, state.imu.gyroscope)
    imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = map(float, state.imu.accelerometer)


def capture(client, node, duration, frame):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState

    joints_out = node.create_publisher(JointState, "joint_states", qos_profile_sensor_data)
    imu_out = node.create_publisher(Imu, "imu/data", qos_profile_sensor_data)
    previous = None
    received = invalid = 0
    deadline = time.monotonic() + duration
    while rclpy.ok() and time.monotonic() < deadline:
        state = client.read_telemetry()
        if state is not None and state.tick != previous:
            previous = state.tick
            joints, imu = JointState(), Imu()
            try:
                fill_messages(state, joints, imu, node.get_clock().now().to_msg(), frame)
            except ValueError:
                invalid += 1
            else:
                joints_out.publish(joints)
                imu_out.publish(imu)
                received += 1
        rclpy.spin_once(node, timeout_sec=0.005)
    return received, invalid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path, help="SDK JSON with local, peer, state_timeout and command_timeout")
    parser.add_argument("--seconds", type=float, default=15)
    parser.add_argument("--imu-frame", default="imu_link")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if not domain.isascii() or not domain.isdigit() or not 0 <= int(domain) <= 232:
        parser.error("Set the ROS_DOMAIN_ID assigned to your team")
    settings = json.loads(args.config.read_text(encoding="utf-8"))
    import rclpy
    from rclpy.node import Node
    from ucl.go1 import Go1Client

    rclpy.init(args=[])
    try:
        node = Node("go1_passive_telemetry")
        try:
            with Go1Client(local=tuple(settings["local"]), peer=tuple(settings["peer"]),
                           state_timeout=settings["state_timeout"],
                           command_timeout=settings["command_timeout"]) as client:
                received, invalid = capture(client, node, args.seconds, args.imu_frame)
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
    print(json.dumps({"published_ticks": received, "invalid_samples": invalid}))
    return 0 if received else 1


if __name__ == "__main__":
    raise SystemExit(main())
