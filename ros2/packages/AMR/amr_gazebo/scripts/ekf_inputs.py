#!/usr/bin/env python3

import math
from copy import deepcopy

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class EkfInputs(Node):
    def __init__(self):
        super().__init__('ekf_inputs')

        self.wheel_pub = self.create_publisher(
            TwistWithCovarianceStamped,
            '/ekf/wheel_twist',
            10,
        )
        self.gyro_pub = self.create_publisher(
            TwistWithCovarianceStamped,
            '/ekf/gyro_twist',
            10,
        )

        self.create_subscription(
            Odometry,
            '/odom',
            self.on_odom,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Imu,
            '/imu/data',
            self.on_imu,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            'EKF inputs ready: wheel velocity + IMU yaw rate; observer mode'
        )

    def on_odom(self, msg):
        if msg.child_frame_id != 'base_footprint':
            self.get_logger().warning(
                'Expected /odom child_frame_id=base_footprint; sample ignored',
                throttle_duration_sec=5.0,
            )
            return

        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z

        if not (math.isfinite(v) and math.isfinite(w)):
            return

        out = TwistWithCovarianceStamped()
        out.header.stamp = deepcopy(msg.header.stamp)
        out.header.frame_id = 'base_footprint'

        out.twist.twist.linear.x = v

        # Differential drive: assume negligible sideways velocity.
        out.twist.twist.linear.y = 0.0

        out.twist.twist.angular.z = w

        # Initial modelling assumptions, not hardware calibration.
        covariance = [0.0] * 36
        covariance[0] = 0.001 ** 2   # Forward velocity variance.
        covariance[7] = 0.01 ** 2    # Sideways constraint variance.
        covariance[35] = 0.01 ** 2   # Wheel yaw-rate variance.
        out.twist.covariance = covariance

        self.wheel_pub.publish(out)

    def on_imu(self, msg):
        if msg.header.frame_id != 'imu_link':
            self.get_logger().warning(
                'Expected /imu/data frame_id=imu_link; sample ignored',
                throttle_duration_sec=5.0,
            )
            return

        # Current AMR mounting: IMU local +Y equals robot +Z.
        w = msg.angular_velocity.y

        if not math.isfinite(w):
            return

        out = TwistWithCovarianceStamped()
        out.header.stamp = deepcopy(msg.header.stamp)
        out.header.frame_id = 'base_footprint'
        out.twist.twist.angular.z = w

        covariance = [0.0] * 36
        covariance[35] = 0.0015 ** 2
        out.twist.covariance = covariance

        self.gyro_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = EkfInputs()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()