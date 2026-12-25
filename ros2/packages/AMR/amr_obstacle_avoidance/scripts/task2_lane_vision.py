#!/usr/bin/env python3

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class Task2LaneVision(Node):
    def __init__(self):
        super().__init__('task2_lane_vision')
        self.declare_parameter('black_threshold', 85)
        self.bridge = CvBridge()

        self.lane_pub = self.create_publisher(
            Vector3Stamped, '/task2/lane_error', 5
        )
        self.debug_pub = self.create_publisher(Image, '/lane/debug_image', 2)
        self.create_subscription(
            Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data
        )

    @staticmethod
    def centers_at_row(mask, row):
        width = mask.shape[1]
        dark = np.mean(mask[row - 1:row + 2], axis=0) > 0.5
        edges = np.diff(np.pad(dark.astype(np.int8), (1, 1)))
        starts = np.flatnonzero(edges == 1)
        ends = np.flatnonzero(edges == -1)

        return [
            (a + b - 1) / 2.0
            for a, b in zip(starts, ends)
            if 2 <= b - a <= 0.12 * width
        ]

    def on_image(self, msg):
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        height, width = image.shape[:2]
        center = (width - 1) / 2.0
        threshold = self.get_parameter('black_threshold').value
        mask = np.max(image, axis=2) < threshold

        debug = None
        if self.debug_pub.get_subscription_count():
            debug = image.copy()

        errors = []
        for fraction in np.linspace(0.55, 0.94, 32):
            row = int(fraction * (height - 1))
            stripes = self.centers_at_row(mask, row)
            left = [x for x in stripes if x < center]
            right = [x for x in stripes if x > center]
            if not left or not right:
                continue

            xl, xr = max(left), min(right)
            span = xr - xl
            if not 0.10 * width <= span <= 0.98 * width:
                continue

            midpoint = (xl + xr) / 2.0
            errors.append((center - midpoint) / (span / 2.0))

            if debug is not None:
                cv2.circle(debug, (round(xl), row), 3, (0, 255, 0), -1)
                cv2.circle(debug, (round(xr), row), 3, (0, 255, 0), -1)
                cv2.circle(debug, (round(midpoint), row), 3, (0, 0, 255), -1)

        result = Vector3Stamped()
        result.header = msg.header
        if len(errors) >= 3:
            group = max(1, len(errors) // 2)
            result.vector.x = float(np.median(errors[-group:]))
            result.vector.y = float(np.median(errors[:group]))
            result.vector.z = 1.0

        self.lane_pub.publish(result)

        if debug is not None:
            cv2.line(debug, (round(center), height // 2),
                     (round(center), height - 1), (255, 160, 0), 1)
            cv2.putText(debug, f'Task 2 | valid rows: {len(errors)}',
                        (12, 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 100, 255), 2)
            out = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            out.header = msg.header
            self.debug_pub.publish(out)


def main():
    rclpy.init()
    node = Task2LaneVision()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()