#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
import cv2
from cv_bridge import CvBridge

from yolo_msgs.msg import DetectionArray
from sensor_msgs.msg import Image


class MaskPublisher(Node):
    def __init__(self):
        super().__init__('mask_publisher')

        self.bridge = CvBridge()

        self.sub = self.create_subscription(
            DetectionArray,
            '/yolo/detections',
            self.detections_cb,
            10
        )

        self.pub = self.create_publisher(Image, '/yolo/mask_image', 10)
        self.get_logger().info('Mask publisher node started')

    def detections_cb(self, msg: DetectionArray):
        if not msg.detections:
            return

        det = msg.detections[0]
        mask_meta = det.mask

        h = mask_meta.height  # 540
        w = mask_meta.width   # 960

        # Accumulate mask across all detections (or just use first)
        combined = np.zeros((h, w), dtype=np.uint8)

        for det in msg.detections:
            points = det.mask.data
            if not points:
                continue

            # Convert contour points to numpy array for fillPoly
            contour = np.array(
                [[int(p.x), int(p.y)] for p in points],
                dtype=np.int32
            ).reshape((-1, 1, 2))

            cv2.fillPoly(combined, [contour], color=255)

        img_msg = self.bridge.cv2_to_imgmsg(combined, encoding='mono8')
        img_msg.header = msg.header
        self.pub.publish(img_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MaskPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
