"""FreeDog HighCmd bridge for the Go1's stock gait."""

from math import isfinite, sqrt
from struct import error as StructError
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from ucl.enums import GaitType, MotorModeHigh
from ucl.highCmd import highCmd
from ucl.highState import highState
from ucl.unitreeConnection import unitreeConnection

from onsite.task2_contract import MotionWatchdog, STOP


class HighLevelDriver(Node):
    def __init__(self):
        super().__init__('go1_task2_highlevel')
        self.enabled = self.declare_parameter('enable_motion', False).value
        local_ip = self.declare_parameter('local_ip', '192.168.123.200').value
        local_port = self.declare_parameter('local_port', 8090).value
        robot_ip = self.declare_parameter('robot_ip', '192.168.123.161').value
        self.peer = (robot_ip, 8082)
        self.guard = MotionWatchdog()
        self.imu = self.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.receive_command, 10)
        self.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data)
        self.connection = unitreeConnection((local_port, *self.peer, local_ip))
        try:
            self.connection.sock.bind((local_ip, local_port))
            self.connection.sock.setblocking(False)
        except OSError:
            self.connection.sock.close()
            raise
        self.command = highCmd()
        if self.enabled:
            self.connection.send(self.command.buildCmd())
        self.next_imu = 0.0
        self.create_timer(0.002, self.exchange)

    def receive_command(self, message):
        self.guard.command((message.linear.x, message.linear.y, message.angular.z), monotonic())

    def receive_scan(self, message):
        if any(isfinite(r) and message.range_min <= r <= message.range_max for r in message.ranges):
            self.guard.scan_at = monotonic()

    def receive_state(self):
        frame = None
        for _ in range(32):
            try:
                packet, sender = self.connection.sock.recvfrom(2048)
            except BlockingIOError:
                break
            if sender == self.peer and len(packet) == 1087 and packet[:2] == b'\xfe\xef':
                frame = packet
        if frame is None:
            return
        state = highState()
        try:
            state.parseData(frame)
        except (ValueError, StructError):
            return
        quaternion = state.imu.quaternion
        gyro = state.imu.gyroscope
        accel = state.imu.accelerometer
        if not all(map(isfinite, (*quaternion, *gyro, *accel))):
            return
        norm = sqrt(sum(q * q for q in quaternion))
        if not 0.9 <= norm <= 1.1:
            return
        now = monotonic()
        self.guard.state_at = now
        if now < self.next_imu:
            return
        self.next_imu = now + 0.01
        message = Imu()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'imu_link'
        q = message.orientation
        q.w, q.x, q.y, q.z = (v / norm for v in quaternion)
        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = map(float, gyro)
        message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z = map(float, accel)
        self.imu.publish(message)

    def send(self, velocity):
        moving = velocity != STOP
        self.command.mode = MotorModeHigh.VEL_WALK if moving else MotorModeHigh.FORCE_STAND
        self.command.gaitType = GaitType.TROT if moving else GaitType.IDLE
        x, y, yaw = velocity
        self.command.velocity, self.command.yawSpeed = [x, y], yaw
        self.connection.send(self.command.buildCmd())

    def exchange(self):
        self.receive_state()
        if self.enabled:
            self.send(self.guard.velocity(monotonic()))

    def close(self):
        try:
            if self.enabled:
                self.send(STOP)
        finally:
            self.connection.sock.close()


def main():
    rclpy.init()
    node = None
    try:
        node = HighLevelDriver()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.close()
            finally:
                node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
