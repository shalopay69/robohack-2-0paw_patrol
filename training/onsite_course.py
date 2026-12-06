"""Measure the onsite gait sequence in headless MuJoCo using the T3 weights."""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from t3_policy import ObservationHistory, WalkingPolicy
from training.gait_objective import heading
from training.local_env import LocalGo1


def course_velocity(phase, position, yaw, start, route_yaw, start_yaw, speed, yaw_rate):
    """Outer loop evaluated with simulated pose as an odometry stand-in."""
    forward = np.array([math.cos(yaw), math.sin(yaw)])
    left = np.array([-forward[1], forward[0]])
    if phase == "turn":
        desired = 1.8 * (start - position)
        return (*np.clip([forward @ desired, left @ desired], -0.5, 0.5), 0.5)
    if phase == "arc":
        radius = speed / yaw_rate
        center = start + radius * np.array([-math.sin(start_yaw), math.cos(start_yaw)])
        radial = position - center
        distance = np.linalg.norm(radial)
        unit = radial / max(distance, 1e-6)
        tangent = np.array([-unit[1], unit[0]])
        desired = speed * tangent + 0.9 * (radius - distance) * unit
        target_yaw = math.atan2(tangent[1], tangent[0])
    else:
        tangent = np.array([math.cos(route_yaw), math.sin(route_yaw)])
        normal = np.array([-tangent[1], tangent[0]])
        desired = speed * tangent - 1.5 * ((position - start) @ normal) * normal
        target_yaw = route_yaw
    error = math.remainder(target_yaw - yaw, math.tau)
    return (float(np.clip(forward @ desired, -0.6, 0.6)),
            float(np.clip(left @ desired, -0.5, 0.5)),
            float(np.clip(yaw_rate + 3.0 * error, -0.5, 0.5)))


def run(model_dir, weights, seed, stabilize_heading=False, track_course=False, *,
        turn_rate=0.4, arc_speed=0.35, arc_yaw_rate=0.1):
    if not all(0.1 <= velocity <= 0.6 for velocity in (turn_rate, arc_speed, arc_yaw_rate)):
        raise ValueError("Positive course speed and yaw commands must be between 0.1 and 0.6")
    arc_radius = arc_speed / arc_yaw_rate
    if not 3.0 <= arc_radius <= 4.0:
        raise ValueError("The commanded arc radius must be between 3 and 4 m")

    policy = WalkingPolicy(weights)
    env = LocalGo1(model_dir, speed=0.4)
    history = env.reset(seed)
    origin = env.data.qpos[:2].copy()
    initial_yaw = heading(env.data.qpos[3:7])
    foot_ids = [env.model.geom(leg).id for leg in ('FR', 'FL', 'RR', 'RL')]
    phases = []

    for name, speed, yaw_rate, limit in [
        ("straight", 0.4, 0.0, 60), ("hold", 0.0, 0.0, 1),
        ("turn", 0.0, turn_rate, 90), ("arc", arc_speed, arc_yaw_rate, 120),
        ("finish_hold", 0.0, 0.0, 2),
    ]:
        env.speed, env.yaw_rate = speed, yaw_rate
        start = env.data.qpos[:2].copy()
        start_time = env.data.time
        start_yaw = last_yaw = heading(env.data.qpos[3:7])
        foot_extent = radial_error = 0.0
        center = start + arc_radius * np.array([-math.sin(start_yaw), math.cos(start_yaw)])
        angle = excursion = lateral = 0.0
        reached = False
        hold = speed == 0 and yaw_rate == 0
        if name == "turn":
            env.history = ObservationHistory(env.frequency, env.swing_height, env.stance_width)
            history = env.observe(np.zeros(12))
        while not env.fell and env.data.time - start_time < limit:
            if track_course and not hold:
                env.speed, env.lateral_speed, env.yaw_rate = course_velocity(
                    name, env.data.qpos[:2], heading(env.data.qpos[3:7]), start, initial_yaw,
                    start_yaw, speed, yaw_rate)
            elif name == "straight" and stabilize_heading:
                # The policy sees a yaw correction computed from the IMU quaternion.
                error = math.remainder(initial_yaw - heading(env.data.qpos[3:7]), math.tau)
                env.yaw_rate = float(np.clip(3.0 * error, -0.5, 0.5))
            if hold:
                env.advance(env.hold_command)
            else:
                history = env.step(policy.action(history))
            xy = env.data.qpos[:2]
            if name == "straight":
                feet = np.abs(env.data.geom_xpos[foot_ids, 1] - origin[1]) + env.model.geom_size[foot_ids, 0]
                foot_extent = max(foot_extent, float(np.max(feet)))
            if name == "arc":
                radial_error = max(radial_error, abs(float(np.linalg.norm(xy - center)) - arc_radius))
            yaw = heading(env.data.qpos[3:7])
            angle += math.remainder(yaw - last_yaw, math.tau)
            last_yaw = yaw
            excursion = max(excursion, float(np.linalg.norm(xy - start)))
            lateral = max(lateral, abs(float(xy[1] - origin[1])))
            reached = ((name == "straight" and xy[0] - origin[0] >= 3)
                       or (name == "turn" and angle >= math.pi)
                       or (name == "arc" and xy[0] <= origin[0]))
            if reached:
                break
        phases.append(dict(phase=name, sim_s=round(env.data.time-start_time, 3),
                           dx_m=round(float(env.data.qpos[0]-start[0]), 3),
                           dy_m=round(float(env.data.qpos[1]-start[1]), 3),
                           yaw_deg=round(math.degrees(angle), 2),
                           max_displacement_m=round(excursion, 3),
                           max_center_offset_from_start_line_y_m=round(lateral, 3),
                           reached=bool((hold or reached) and not env.fell), fell=bool(env.fell)))
        if name == "straight":
            phases[-1]["max_foot_offset_m"] = round(foot_extent, 3)
            phases[-1]["feet_within_corridor"] = foot_extent <= 0.4
        if name == "arc":
            phases[-1]["max_radial_error_m"] = round(radial_error, 3)
        if not phases[-1]["reached"]:
            break
    return dict(seed=seed, stabilize_heading=stabilize_heading, track_course=track_course,
                turn_rate=turn_rate, arc_speed=arc_speed, arc_yaw_rate=arc_yaw_rate, phases=phases)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model_dir", type=Path)
    parser.add_argument("--weights", type=Path, default=Path(__file__).resolve().parents[1] / "t3_weights.npz")
    parser.add_argument("--seed", type=int, default=4700)
    parser.add_argument("--stabilize-heading", action="store_true")
    parser.add_argument("--track-course", action="store_true", help="Test pose feedback using simulated odometry")
    parser.add_argument("--turn-rate", type=float, default=0.4)
    parser.add_argument("--arc-speed", type=float, default=0.35)
    parser.add_argument("--arc-yaw-rate", type=float, default=0.1)
    args = parser.parse_args()
    print(json.dumps(run(args.model_dir, args.weights, args.seed, args.stabilize_heading, args.track_course,
                         turn_rate=args.turn_rate, arc_speed=args.arc_speed, arc_yaw_rate=args.arc_yaw_rate), indent=2))
