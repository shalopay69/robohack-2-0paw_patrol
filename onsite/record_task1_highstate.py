#!/usr/bin/env python3
"""Record SDK HighState on Go1 without publishing periodic motion commands."""

import argparse
import json
import math
from pathlib import Path
import select
import socket
import struct
import sys
import time


SPORT = ("192.168.123.161", 8082)
ROCKER = struct.Struct("<2sH5f")
HIGH_MOTOR = struct.Struct("<B7fb2I")


def decode_frame(packet):
    from ucl.highState import highState

    if len(packet) != 1087 or packet[:2] != b"\xfe\xef":
        raise ValueError("Unexpected HighState frame")
    state = highState()
    state.parseData(packet)
    imu = state.imu
    # HighState uses the original packed MotorState, unlike compressed LowState.
    # FreeDog beta.3 uses the LowState motor stride in highState.parseData().
    motors = [HIGH_MOTOR.unpack_from(packet, 75 + i * HIGH_MOTOR.size) for i in range(12)]
    q, dq, torque = ([motor[field] for motor in motors] for field in (1, 2, 4))
    values = (
        *imu.quaternion, *imu.rpy, *imu.gyroscope, *imu.accelerometer,
        *q, *dq, *torque, *state.position, *state.velocity, state.yawSpeed,
    )
    if not all(map(math.isfinite, values)) or not 0.9 <= math.sqrt(sum(x * x for x in imu.quaternion)) <= 1.1:
        raise ValueError("Invalid HighState IMU or motor values")

    raw_remote = bytes(state.wirelessRemote)
    header, keys, lx, rx, ry, l2, ly = ROCKER.unpack_from(raw_remote)
    remote = None
    if header == b"\x55\x51" and all(math.isfinite(x) and abs(x) <= 1.1 for x in (lx, rx, ry, l2, ly)):
        remote = {"keys": keys, "lx": lx, "ly": ly, "rx": rx, "ry": ry, "l2": l2}
    # The stock HighState on this Go1 encodes XYZW, as confirmed against its RPY.
    x, y, z, w = imu.quaternion
    return {
        "quaternion_wxyz": [w, x, y, z],
        "orientation_rpy_rad": imu.rpy,
        "gyroscope_rad_s": imu.gyroscope,
        "accelerometer_m_s2": imu.accelerometer,
        "joint_position_rad": q,
        "joint_velocity_rad_s": dq,
        "joint_torque_est_nm": torque,
        "body_position_odom_m": state.position,
        "body_velocity_mps": state.velocity,
        "yaw_rate_rad_s": state.yawSpeed,
        "remote": remote,
        "remote_raw_hex": raw_remote.hex(),
        "highstate_raw_hex": packet.hex(),
    }


def record(args):
    from ucl.highCmd import highCmd
    from ucl.unitreeConnection import unitreeConnection

    frames = remote_frames = requests = 0
    first = last = None
    ready = False
    stop_requests = False
    connection = unitreeConnection((args.port, *SPORT, args.local))
    with connection.sock, args.output.open("x", encoding="utf-8", buffering=1) as output:
        connection.sock.bind((args.local, args.port))
        connection.sock.settimeout(0.05)
        repeating = args.step_test or args.manual_pass
        neutral = highCmd().buildCmd() if args.request_telemetry or repeating else None
        started = next_request = time.monotonic()
        request_seconds = 5 if args.step_test else args.seconds
        if args.until_enter:
            request_seconds = math.inf
        deadline = started + request_seconds + int(repeating)
        last_packet = started
        ready_limit = 2 if args.step_test else 5
        try:
            while (now := time.monotonic()) < deadline:
                if args.manual_pass and select.select([sys.stdin], [], [], 0)[0]:
                    sys.stdin.readline()
                    break
                if args.manual_pass and (
                    (not ready and now - started >= ready_limit) or (ready and now - last_packet >= 2)
                ):
                    print("Поток остановился. Останови Go1 штатным пультом.", flush=True)
                    break
                one_request = args.request_telemetry and requests == 0
                keepalive = (
                    repeating and not stop_requests and now >= next_request
                    and now - started < request_seconds
                )
                if one_request or keepalive:
                    connection.send(neutral)
                    requests += 1
                    next_request = now + 0.5
                try:
                    packet, source = connection.sock.recvfrom(2048)
                except socket.timeout:
                    continue
                if source != SPORT:
                    continue
                wall, received_at = time.time_ns(), time.monotonic_ns()
                try:
                    frame = decode_frame(packet)
                except (ValueError, struct.error):
                    continue
                frame.update(received_unix_ns=wall, received_monotonic_ns=received_at)
                output.write(json.dumps(frame, allow_nan=False, separators=(",", ":")) + "\n")
                if first is None:
                    first = received_at
                last = received_at
                last_packet = now
                frames += 1
                remote_frames += frame["remote"] is not None
                if args.step_test:
                    speed = math.hypot(*frame["body_velocity_mps"][:2])
                    turning = abs(frame["yaw_rate_rad_s"])
                    if not stop_requests and (speed > 0.6 or turning > 0.6):
                        stop_requests = True
                        print("ТЕСТ ПРЕРВАН. Отпусти стик.", flush=True)
                    if not ready and not stop_requests and remote_frames >= 3 and now - started < ready_limit:
                        ready = True
                        print("ШАГ СЕЙЧАС. Сделай один медленный шаг и отпусти стик.", flush=True)
                if args.manual_pass and not ready and remote_frames >= 3:
                    ready = True
                    print("МОЖНО НАЧИНАТЬ. Веди Go1 пультом. После остановки нажми Enter.", flush=True)
        except KeyboardInterrupt:
            pass
    span = (last - first) / 1e9 if frames else 0
    print(json.dumps({
        "highstate_frames": frames, "remote_frames": remote_frames, "span_s": span,
        "requests": requests, "ready_signal": ready,
    }))
    return 0 if frames else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--local", default="192.168.123.200")
    parser.add_argument("--port", type=int, default=8095)
    duration = parser.add_mutually_exclusive_group()
    duration.add_argument("--seconds", type=float, default=8)
    duration.add_argument("--until-enter", action="store_true", help="Record a manual pass until Enter")
    parser.add_argument("--output", type=Path, required=True)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--request-telemetry", action="store_true")
    mode.add_argument("--step-test", action="store_true")
    mode.add_argument("--manual-pass", action="store_true")
    parser.add_argument("--enable-motion", action="store_true")
    args = parser.parse_args()
    if (args.request_telemetry or args.step_test or args.manual_pass) and not args.enable_motion:
        parser.error("Any telemetry request requires --enable-motion")
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be a UDP port from 1 to 65535")
    if args.until_enter and not args.manual_pass:
        parser.error("--until-enter requires --manual-pass")
    if args.manual_pass and not sys.stdin.isatty():
        parser.error("--manual-pass requires an interactive terminal")
    if args.manual_pass and not args.until_enter and args.seconds > 45:
        parser.error("--manual-pass with --seconds allows at most 45 seconds")
    try:
        return record(args)
    except OSError as error:
        parser.exit(1, str(error) + "\n")


if __name__ == "__main__":
    raise SystemExit(main())
