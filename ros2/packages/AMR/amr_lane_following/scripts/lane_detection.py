#!/usr/bin/env python3

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class LaneDetection(Node):
    def __init__(self):
        super().__init__('lane_detection')

        self.declare_parameter('black_threshold', 85)
        self.bridge = CvBridge()

        self.error_pub = self.create_publisher(
            Vector3Stamped, '/lane/error', 5
        )
        self.debug_pub = self.create_publisher(
            Image, '/lane/debug_image', 2
        )
        self.create_subscription(
            Image,
            '/camera/image_raw',
            self.on_image,
            qos_profile_sensor_data,
        )

    @staticmethod
    def tape_tip(half_mask, x_offset, crop_top, image_width):
        """Locate the upper tip of a visible tape segment."""
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            half_mask, connectivity=8
        )

        best_tip = None
        best_area = 0

        for label in range(1, count):
            _, y, width, height, area = stats[label]

            # A stripe cut by the top crop edge has no visible end there.
            if y == 0 or width < 4 or height < 4 or area < 20:
                continue

            tip_columns = np.flatnonzero(labels[y] == label)
            if tip_columns.size == 0:
                continue

            tip_x = x_offset + float(np.mean(tip_columns))
            tip_y = crop_top + int(y)

            if not 0.02 * image_width < tip_x < 0.98 * image_width:
                continue

            if area > best_area:
                best_area = area
                best_tip = (tip_x, tip_y)

        return best_tip

    @staticmethod
    def stripe_centers(mask, row):
        """Get centers of dark horizontal runs at one image row."""
        dark = np.mean(mask[row - 1:row + 2], axis=0) > 0.5
        edges = np.diff(np.pad(dark.astype(np.int8), (1, 1)))
        starts = np.flatnonzero(edges == 1)
        ends = np.flatnonzero(edges == -1)

        image_width = mask.shape[1]
        return [
            (start + end - 1) / 2.0
            for start, end in zip(starts, ends)
            if 2 <= end - start <= 0.12 * image_width
        ]

    def on_image(self, msg):
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        threshold = self.get_parameter('black_threshold').value
        mask = (gray < threshold).astype(np.uint8)

        height, width = mask.shape
        center = (width - 1) / 2.0
        split = width // 2
        crop_top = int(0.51 * height)

        debug = None
        if self.debug_pub.get_subscription_count() > 0:
            debug = image.copy()

        left_tip = self.tape_tip(
            mask[crop_top:, :split], 0, crop_top, width
        )
        right_tip = self.tape_tip(
            mask[crop_top:, split:], split, crop_top, width
        )

        end_visible = False
        if left_tip is not None and right_tip is not None:
            lx, ly = left_tip
            rx, ry = right_tip
            tip_width_fraction = (rx - lx) / width

            end_visible = (
                min(ly, ry) >= 0.60 * height
                and abs(ly - ry) <= 0.045 * height
                and 0.18 <= tip_width_fraction <= 0.96
                and abs((lx + rx) / 2.0 - center) <= 0.15 * width
            )

        errors = []

        for fraction in np.linspace(0.54, 0.94, 32):
            row = int(fraction * (height - 1))
            candidates = self.stripe_centers(mask, row)

            left = [x for x in candidates if x < center]
            right = [x for x in candidates if x > center]
            if not left or not right:
                continue

            left_x = max(left)
            right_x = min(right)
            span = right_x - left_x

            if not 0.10 * width <= span <= 0.98 * width:
                continue

            midpoint = (left_x + right_x) / 2.0

            # Positive error means the lane center is to the robot's left.
            errors.append((center - midpoint) / (span / 2.0))

            if debug is not None:
                cv2.circle(debug, (round(left_x), row), 3, (0, 255, 0), -1)
                cv2.circle(debug, (round(right_x), row), 3, (0, 255, 0), -1)
                cv2.circle(debug, (round(midpoint), row), 3, (0, 0, 255), -1)

        result = Vector3Stamped()
        result.header = msg.header

        # Normally require three rows. Accept two when the endpoint
        # geometry supplies additional evidence for the same lane.
        if len(errors) >= 3 or (end_visible and len(errors) >= 2):
            group = max(1, len(errors) // 2)
            result.vector.x = float(np.median(errors[-group:]))
            result.vector.y = float(np.median(errors[:group]))
            result.vector.z = 2.0 if end_visible else 1.0

        self.error_pub.publish(result)

        if debug is not None:
            if end_visible:
                for x, y in (left_tip, right_tip):
                    cv2.circle(debug, (round(x), y), 7, (255, 0, 255), 2)

            mode = int(result.vector.z)
            label = {0: 'NO LANE', 1: 'TRACK', 2: 'END VISIBLE'}[mode]

            cv2.line(
                debug,
                (round(center), height // 2),
                (round(center), height - 1),
                (255, 160, 0),
                1,
            )
            cv2.putText(
                debug,
                f'{label} | rows: {len(errors)}',
                (12, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 100, 255),
                2,
            )

            debug_msg = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_pub.publish(debug_msg)


def main():
    rclpy.init()
    node = LaneDetection()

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