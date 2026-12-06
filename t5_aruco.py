import json
from functools import partial

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Int32MultiArray, String
from std_srvs.srv import Trigger


CAMERAS = ('camera', 'camera_chin', 'camera_left', 'camera_right', 'camera_rearDown')


class Detector:
    def __init__(self, dictionary_name='DICT_4X4_50'):
        cv2.setNumThreads(1)
        dictionary_id = getattr(cv2.aruco, dictionary_name, None)
        if not dictionary_name.startswith('DICT_') or not isinstance(dictionary_id, int):
            raise ValueError(f'Unsupported ArUco dictionary: {dictionary_name}')
        self.dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.parameters = cv2.aruco.DetectorParameters()
        else:
            self.parameters = cv2.aruco.DetectorParameters_create()
        self.parameters.minMarkerPerimeterRate = 0.025
        self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.parameters.errorCorrectionRate = 0.5
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detect_markers = cv2.aruco.ArucoDetector(self.dictionary, self.parameters).detectMarkers
        else:
            self.detect_markers = partial(
                cv2.aruco.detectMarkers, dictionary=self.dictionary, parameters=self.parameters,
            )

    def detect(self, gray):
        _, ids, _ = self.detect_markers(gray)
        return [] if ids is None else sorted({int(i) for i in ids.ravel()})


def raw_grayscale(message):
    if (message.encoding != 'rgb8' or message.width <= 0 or message.height <= 0
            or message.step < 3 * message.width or len(message.data) != message.height * message.step):
        return None
    buffer = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
    pixels = buffer[:, :message.width * 3].reshape(message.height, message.width, 3)
    return cv2.cvtColor(pixels, cv2.COLOR_RGB2GRAY)


def compressed_grayscale(message):
    if not message.data or 'compresseddepth' in message.format.lower():
        return None
    try:
        return cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    except cv2.error:
        return None


class ArucoNode(Node):
    def __init__(self):
        super().__init__('go1_t5_aruco')
        compressed = self.declare_parameter('compressed', False).value
        dictionary = self.declare_parameter('dictionary', 'DICT_4X4_50').value
        suffix = 'image_raw/compressed' if compressed else 'image_raw'
        topics = self.declare_parameter(
            'image_topics', [f'/{camera}/{suffix}' for camera in CAMERAS],
        ).value
        self.detector = Detector(dictionary)
        self.publisher = self.create_publisher(String, '/aruco/detections', 10)
        self.totals = self.create_publisher(
            Int32MultiArray, '/aruco/unique_ids', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.unique = set()
        self.totals.publish(Int32MultiArray())
        self.create_service(Trigger, '~/reset', self.reset)
        reliability = ReliabilityPolicy.BEST_EFFORT if compressed else ReliabilityPolicy.RELIABLE
        qos = QoSProfile(depth=1, reliability=reliability)
        self.last_frames = {}
        self.decode = compressed_grayscale if compressed else raw_grayscale
        message_type = CompressedImage if compressed else Image
        for topic in dict.fromkeys(topics):
            self.create_subscription(message_type, topic, partial(self.receive, topic=topic), qos)

    def receive(self, message, *, topic):
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp
        previous = self.last_frames.get(topic)
        if age > 350_000_000 or (previous is not None and stamp - previous < 95_000_000):
            return
        self.last_frames[topic] = stamp
        gray = self.decode(message)
        if gray is None:
            return
        ids = self.detector.detect(gray)
        if ids:
            detection = {'ids': ids, 'camera_topic': topic, 'stamp_ns': stamp}
            self.publisher.publish(String(data=json.dumps(detection, separators=(',', ':'))))
            if not self.unique.issuperset(ids):
                self.unique.update(ids)
                self.totals.publish(Int32MultiArray(data=sorted(self.unique)))

    def reset(self, request, response):
        self.unique.clear()
        self.totals.publish(Int32MultiArray())
        response.success = True
        return response


def main():
    rclpy.init()
    node = ArucoNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
