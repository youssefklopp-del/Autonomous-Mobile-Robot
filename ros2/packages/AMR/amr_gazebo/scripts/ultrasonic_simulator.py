#!/usr/bin/env python3
"""Ideal ultrasonic first echoes from a circular cone of Gazebo GPU rays.

Acoustic multipath, propagation latency and stochastic noise are not modelled.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Range
from sensor_msgs_py import point_cloud2


class UltrasonicSimulator(Node):
    def __init__(self):
        super().__init__('ultrasonic_simulator')
        defaults = {
            'min_range': 0.03,
            'max_range': 2.0,
            'field_of_view': math.radians(15),
            'update_rate': 20.0,
            'horizontal_samples': 31,
            'vertical_samples': 15,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.minimum = self.get_parameter('min_range').value
        self.maximum = self.get_parameter('max_range').value
        self.fov = self.get_parameter('field_of_view').value
        self.width = self.get_parameter('horizontal_samples').value
        self.height = self.get_parameter('vertical_samples').value
        if not (
            0 < self.minimum < self.maximum
            and 0 < self.fov < math.pi
            and self.width > 1 and self.height > 1
        ):
            raise ValueError('Invalid ultrasonic geometry settings')

        # Gazebo orders the rectangular grid row-by-row from minimum angles.
        # Keep only rays inside the circular acoustic cone.
        half = self.fov / 2
        self.cone_indices = []
        for row in range(self.height):
            vertical = -half + row * self.fov / (self.height - 1)
            for column in range(self.width):
                horizontal = -half + column * self.fov / (self.width - 1)
                if math.cos(vertical) * math.cos(horizontal) >= math.cos(half) - 1e-9:
                    self.cone_indices.append(row * self.width + column)

        self.publisher = self.create_publisher(Range, '/ultrasonic/range', 5)
        self.create_subscription(
            PointCloud2, '/ultrasonic/echo/points', self.on_echo,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'ULTRASONIC | range={self.minimum:.2f}..{self.maximum:.2f} m | '
            f'cone={math.degrees(self.fov):.1f} deg | '
            f'output=/ultrasonic/range | frame=ultrasonic_link'
        )

    def first_echo(self, points):
        nearest = math.inf
        for index in self.cone_indices:
            x, y, z = (float(value) for value in points[index])
            # All rays face +X. Gazebo clips depth to signed infinity. Inspect
            # X before an infinite depth multiplied by zero creates NaN in Y/Z.
            if x == -math.inf:
                return -math.inf
            if x == math.inf:
                continue
            if not all(math.isfinite(value) for value in (x, y, z)):
                return math.nan
            distance = math.sqrt(x*x + y*y + z*z)
            if distance < self.minimum - 1e-6:
                return -math.inf
            if distance <= self.maximum + 1e-6:
                nearest = min(nearest, max(self.minimum, min(distance, self.maximum)))
        return nearest

    def on_echo(self, msg):
        if (
            msg.header.frame_id != 'ultrasonic_link'
            or msg.width != self.width or msg.height != self.height
        ):
            self.get_logger().error(
                'Ultrasonic echo frame/grid mismatch; check the Xacro and YAML settings',
                throttle_duration_sec=2.0,
            )
            return
        try:
            points = point_cloud2.read_points(
                msg, field_names=('x', 'y', 'z'), skip_nans=False,
            ).reshape(-1)
            distance = self.first_echo(points)
        except (AssertionError, ValueError, IndexError, TypeError) as error:
            self.get_logger().error(
                f'Invalid ultrasonic echo data: {error}', throttle_duration_sec=2.0,
            )
            return

        reading = Range()
        reading.header = msg.header
        reading.radiation_type = Range.ULTRASOUND
        reading.field_of_view = float(self.fov)
        reading.min_range = float(self.minimum)
        reading.max_range = float(self.maximum)
        reading.range = float(distance)
        self.publisher.publish(reading)


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
