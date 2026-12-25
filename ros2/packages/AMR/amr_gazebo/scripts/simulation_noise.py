#!/usr/bin/env python3
"""Optional motion-command and sensor perturbations for AMR simulation.

Only launched with noise:=true. Clean signals use /noise/*_clean. Controllers
retain their original topic names. The motion disturbance changes the command
actually sent to Gazebo, so its effect is present in the simulated trajectory.
"""

from copy import deepcopy
import math
import random

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range


class SimulationNoise(Node):
    def __init__(self):
        super().__init__('simulation_noise')
        defaults = {
            'seed': 443,
            'motion_linear_std': 0.002,
            'motion_angular_std': 0.005,
            'motion_correlation_time': 0.4,
            'command_timeout': 0.25,
            'imu_gyro_std': 0.0015,
            'imu_accel_std': 0.01,
            'wheel_speed_std': 0.001,
            'ultrasonic_std': 0.005,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        values = {name: self.get_parameter(name).value for name in defaults}
        for name, value in values.items():
            if name != 'seed' and (not math.isfinite(value) or value < 0):
                raise ValueError(f'{name} must be finite and nonnegative')
        if values['motion_correlation_time'] <= 0 or values['command_timeout'] <= 0:
            raise ValueError('Noise correlation time and command timeout must be positive')
        self.settings = values

        # Independent streams keep gyro or echo arrival counts from changing
        # the disturbance sequence used by another channel.
        self.motion_rng = random.Random(values['seed'])
        self.imu_rng = random.Random(values['seed'] + 1)
        self.wheel_rng = random.Random(values['seed'] + 2)
        self.range_rng = random.Random(values['seed'] + 3)
        self.last_command = Twist()
        self.command_time = None
        self.last_tick = None
        self.last_log = -math.inf
        self.linear_disturbance = 0.0
        self.angular_disturbance = 0.0
        self.gyro_delta = 0.0
        self.wheel_delta = 0.0
        self.range_delta = 0.0

        self.applied_pub = self.create_publisher(Twist, '/noise/cmd_vel_applied', 5)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 5)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 5)
        self.range_pub = self.create_publisher(Range, '/ultrasonic/range', 5)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 5)
        self.create_subscription(
            Imu, '/noise/imu_clean', self.on_imu, qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry, '/noise/odom_clean', self.on_odom, qos_profile_sensor_data,
        )
        self.create_subscription(
            Range, '/noise/ultrasonic_clean', self.on_range, qos_profile_sensor_data,
        )
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f'NOISE ENABLED | seed={values["seed"]} | '
            f'motion_std=({values["motion_linear_std"]} m/s, '
            f'{values["motion_angular_std"]} rad/s) | '
            f'gyro_std={values["imu_gyro_std"]} rad/s | '
            f'wheel_std={values["wheel_speed_std"]} m/s | '
            f'ultrasonic_std={values["ultrasonic_std"]} m'
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def reset_motion(self):
        self.linear_disturbance = 0.0
        self.angular_disturbance = 0.0
        self.applied_pub.publish(Twist())

    def on_command(self, msg):
        v, w = msg.linear.x, msg.angular.z
        if not math.isfinite(v) or not math.isfinite(w):
            self.command_time = None
            self.reset_motion()
            return
        self.last_command = deepcopy(msg)
        self.command_time = self.now()
        if v == 0.0 and w == 0.0:
            # An explicit stop is forwarded immediately, without perturbation.
            self.reset_motion()

    def on_imu(self, msg):
        result = deepcopy(msg)
        gyro_std = self.settings['imu_gyro_std']
        accel_std = self.settings['imu_accel_std']
        for axis in ('x', 'y', 'z'):
            rate = getattr(msg.angular_velocity, axis)
            accel = getattr(msg.linear_acceleration, axis)
            if math.isfinite(rate):
                delta = self.imu_rng.gauss(0.0, gyro_std)
                setattr(result.angular_velocity, axis, rate + delta)
                if axis == 'y':
                    self.gyro_delta = delta
            if math.isfinite(accel):
                setattr(result.linear_acceleration, axis, accel + self.imu_rng.gauss(0.0, accel_std))
        self.imu_pub.publish(result)

    def on_odom(self, msg):
        result = deepcopy(msg)
        if math.isfinite(msg.twist.twist.linear.x):
            self.wheel_delta = self.wheel_rng.gauss(0.0, self.settings['wheel_speed_std'])
            result.twist.twist.linear.x += self.wheel_delta
        # The pose/TF remain the simulator's odometry reference. Only the wheel
        # speed channel consumed by the controllers is perturbed in this study.
        self.odom_pub.publish(result)

    def on_range(self, msg):
        result = deepcopy(msg)
        self.range_delta = 0.0
        if (
            math.isfinite(msg.range)
            and msg.min_range <= msg.range <= msg.max_range
        ):
            delta = self.range_rng.gauss(0.0, self.settings['ultrasonic_std'])
            result.range = max(msg.min_range, min(msg.max_range, msg.range + delta))
            self.range_delta = result.range - msg.range
        # Preserve no-echo (+inf), too-close (-inf) and invalid (NaN) semantics.
        self.range_pub.publish(result)

    def tick(self):
        now = self.now()
        dt = 0.05 if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        age = math.inf if self.command_time is None else now - self.command_time
        v, w = self.last_command.linear.x, self.last_command.angular.z
        if (
            dt <= 0.0 or dt > self.settings['command_timeout']
            or not 0.0 <= age <= self.settings['command_timeout']
            or v == 0.0 and w == 0.0
        ):
            self.reset_motion()
            return

        alpha = math.exp(-dt / self.settings['motion_correlation_time'])
        innovation = math.sqrt(1.0 - alpha * alpha)
        self.linear_disturbance = (
            alpha * self.linear_disturbance
            + innovation * self.motion_rng.gauss(0.0, self.settings['motion_linear_std'])
        )
        self.angular_disturbance = (
            alpha * self.angular_disturbance
            + innovation * self.motion_rng.gauss(0.0, self.settings['motion_angular_std'])
        )

        applied = deepcopy(self.last_command)
        # Limit experimental command excursions to three configured stds.
        v_limit = 3 * self.settings['motion_linear_std']
        w_limit = 3 * self.settings['motion_angular_std']
        dv = max(-v_limit, min(v_limit, self.linear_disturbance))
        dw = max(-w_limit, min(w_limit, self.angular_disturbance))
        if v != 0.0:
            # Avoid reversing a low-speed approach command due to a noise draw.
            dv = max(-0.5 * abs(v), min(0.5 * abs(v), dv))
            applied.linear.x += dv
        applied.angular.z += dw
        self.applied_pub.publish(applied)

        if now < self.last_log or now - self.last_log >= 2.0:
            self.last_log = now
            self.get_logger().info(
                f'NOISE | v_req={v:.4f} v_applied={applied.linear.x:.4f} m/s | '
                f'w_req={w:+.4f} w_applied={applied.angular.z:+.4f} rad/s | '
                f'gyro_y_delta={self.gyro_delta:+.5f} rad/s | '
                f'wheel_delta={self.wheel_delta:+.5f} m/s | '
                f'range_delta={self.range_delta:+.5f} m'
            )


def main(args=None):
    rclpy.init(args=args)
    node = SimulationNoise()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.reset_motion()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
