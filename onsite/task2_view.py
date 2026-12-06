"""Decode the three compressed streams locally on the RViz workstation."""

from functools import partial

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

from onsite.task2_contract import CAMERA_TOPICS


class CameraView(Node):
    def __init__(self):
        super().__init__('go1_task2_camera_view')
        cv2.setNumThreads(1)
        for name, topic in zip(('front', 'left', 'right'), CAMERA_TOPICS):
            output = self.create_publisher(Image, f'/task2_view/{name}', qos_profile_sensor_data)
            self.create_subscription(CompressedImage, topic, partial(self.decode, output=output), qos_profile_sensor_data)

    def decode(self, packet, output):
        if not packet.data:
            return
        image = cv2.imdecode(np.frombuffer(packet.data, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return
        raw = Image()
        raw.header = packet.header
        raw.height, raw.width = image.shape[:2]
        raw.step = raw.width * 3
        raw.encoding = 'bgr8'
        raw.data = image.tobytes()
        output.publish(raw)


def main():
    rclpy.init()
    node = CameraView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
