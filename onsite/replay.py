"""Evaluate T3 on a passive ROS 2 bag, entirely offline."""
import argparse
import json
from pathlib import Path

import numpy as np

from onsite.telemetry import JOINTS
from t3_policy import ObservationHistory, POLICY_PERIOD, WalkingPolicy, joint_targets


def samples(bag, storage):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu, JointState

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    channels = {"/joint_states": JointState, "/imu/data": Imu}
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    for name, cls in channels.items():
        if types.get(name) != "sensor_msgs/msg/" + cls.__name__:
            raise ValueError(f"Missing or incompatible bag topic {name}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(channels)))
    pending = {}
    while reader.has_next():
        topic, wire, _ = reader.read_next()
        msg = deserialize_message(wire, channels[topic])
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        pair = pending.setdefault(stamp, {})
        pair[topic] = msg
        if len(pair) == 2:
            del pending[stamp]
            yield stamp, pair["/joint_states"], pair["/imu/data"]
        if len(pending) > 256:
            del pending[next(iter(pending))]


def evaluate(stream, policy, speed):
    history = ObservationHistory()
    previous = np.zeros(12)
    last = next_due = None
    worst_delta = 0.0
    frames = resets = 0
    period = round(POLICY_PERIOD * 1e9)
    for stamp, joints, imu in stream:
        if last is not None and (stamp <= last or stamp < next_due):
            continue
        if last is not None and stamp - last > 100_000_000:
            history = ObservationHistory()
            previous.fill(0.0)
            next_due = None
            resets += 1
        if len(set(joints.name)) != len(joints.name):
            raise ValueError("Duplicate joint name")
        indices = [joints.name.index(name) for name in JOINTS]
        q, dq = np.asarray(joints.position)[indices], np.asarray(joints.velocity)[indices]
        quat = np.array([imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z])
        if not (np.isfinite(q).all() and np.isfinite(dq).all() and 0.9 <= np.linalg.norm(quat) <= 1.1):
            raise ValueError("Invalid recorded joint or IMU observation")
        obs = history.append(q, dq, quat, (speed, 0.0, 0.0), previous)
        previous = np.clip(policy.action(obs), -10.0, 10.0)
        if not np.isfinite(previous).all():
            raise ValueError("Nonfinite policy output")
        worst_delta = max(worst_delta, float(np.max(np.abs(joint_targets(previous) - q))))
        last = stamp
        if next_due is None:
            next_due = stamp
        next_due += ((stamp - next_due) // period + 1) * period
        frames += 1
    if not frames:
        raise ValueError("No matching joint/IMU samples with a common header stamp")
    return {"policy_frames": frames, "history_resets": resets, "max_raw_target_delta_rad": worst_delta}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--storage", default="sqlite3", choices=("sqlite3", "mcap"))
    parser.add_argument("--speed", type=float, default=0.4)
    args = parser.parse_args()
    if not 0.1 <= args.speed <= 0.6:
        parser.error("--speed must be between 0.1 and 0.6 m/s for the walking policy")
    weights = Path(__file__).resolve().parents[1] / "t3_weights.npz"
    print(json.dumps(evaluate(samples(args.bag, args.storage), WalkingPolicy(weights), args.speed)))
