#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def angle_difference(target, current):
    return math.atan2(
        math.sin(target - current),
        math.cos(target - current),
    )


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class LaneController(Node):
    def __init__(self):
        super().__init__('lane_controller')

        self.declare_parameter('cruise_speed', 0.18)
        self.declare_parameter('goal_distance', 10.0)
        self.declare_parameter('sensor_timeout', 0.60)

        self.origin = None
        self.yaw = 0.0
        self.speed = 0.0
        self.progress = 0.0
        self.max_cross_track = 0.0

        self.near_error = 0.0
        self.far_error = 0.0
        self.yaw_rate = 0.0
        self.lane_valid = False
        self.sensor_stamps = {}

        self.tracked_normal_lane = False
        self.end_frames = 0
        self.last_end_stamp = None
        self.end_confirmed = False

        self.done = False
        self.state = None
        self.first_motion_time = None

        # Timestamp used only for terminal reporting.
        self.last_progress_log = None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 5)

        self.create_subscription(
            Vector3Stamped, '/lane/error', self.on_lane, 5
        )
        self.create_subscription(
            Imu, '/imu/data', self.on_imu, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, '/odom', self.on_odom, qos_profile_sensor_data
        )

        self.create_timer(0.05, self.control)

    def on_lane(self, msg):
        stamp = stamp_seconds(msg.header.stamp)
        self.sensor_stamps['camera'] = stamp

        self.near_error = msg.vector.x
        self.far_error = msg.vector.y
        mode = int(msg.vector.z)
        self.lane_valid = mode in (1, 2)

        if mode == 1:
            self.tracked_normal_lane = True

        if mode != 2 or not self.tracked_normal_lane:
            self.end_frames = 0
            self.last_end_stamp = None
            return

        # Confirm the endpoint across distinct consecutive camera frames.
        if self.last_end_stamp is not None:
            gap = stamp - self.last_end_stamp
            if gap == 0:
                return
            if gap < 0 or gap > 0.5:
                self.end_frames = 0

        self.last_end_stamp = stamp
        self.end_frames += 1

        if self.end_frames >= 3 and not self.end_confirmed:
            self.end_confirmed = True
            self.get_logger().info(
                f'Tape end visually confirmed at {self.progress:.3f} m'
            )

    def on_imu(self, msg):
        self.sensor_stamps['imu'] = stamp_seconds(msg.header.stamp)

        # The tested AMR mounting maps positive robot yaw to imu_link.y.
        self.yaw_rate = msg.angular_velocity.y

    def on_odom(self, msg):
        self.sensor_stamps['odom'] = stamp_seconds(msg.header.stamp)

        position = msg.pose.pose.position
        q = msg.pose.pose.orientation

        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self.speed = msg.twist.twist.linear.x

        if self.origin is None:
            self.origin = (position.x, position.y, self.yaw)

        start_x, start_y, start_heading = self.origin
        dx = position.x - start_x
        dy = position.y - start_y

        self.progress = dx * math.cos(start_heading) + dy * math.sin(start_heading)
        cross_track = -dx * math.sin(start_heading) + dy * math.cos(start_heading)
        self.max_cross_track = max(self.max_cross_track, abs(cross_track))

    def set_state(self, state):
        if state != self.state:
            self.state = state
            self.get_logger().info(state)

    def stop(self):
        self.cmd_pub.publish(Twist())

    def log_progress(self, now, goal, cmd_v, cmd_w, stale=()):
        """Report existing measurements and commands once per second."""
        if self.last_progress_log is not None:
            if 0.0 <= now - self.last_progress_log < 1.0:
                return
        self.last_progress_log = now

        if self.origin is None:
            motion = 'progress=waiting for odom'
        else:
            remaining = max(0.0, goal - self.progress)
            odom_label = ' (stale)' if 'odom' in stale else ''
            motion = (
                f'progress={self.progress:.2f}/{goal:.2f} m | '
                f'left={remaining:.2f} m | '
                f'v_odom={self.speed:.2f} m/s{odom_label}'
            )

        if 'camera' in stale:
            vision = 'no fresh camera data'
        elif self.lane_valid:
            vision = f'near={self.near_error:+.3f}, far={self.far_error:+.3f}'
        else:
            vision = 'no lane'

        self.get_logger().info(
            f'PROGRESS | {motion} | '
            f'cmd_v={cmd_v:.2f} m/s | cmd_w={cmd_w:+.3f} rad/s | '
            f'vision={vision} | state={self.state}'
        )

    def control(self):
        if self.done:
            self.stop()
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        goal = self.get_parameter('goal_distance').value
        timeout = self.get_parameter('sensor_timeout').value
        cruise = self.get_parameter('cruise_speed').value

        if self.origin is not None and self.progress >= goal:
            self.done = True
            self.stop()

            elapsed = 0.0
            if self.first_motion_time is not None:
                elapsed = now - self.first_motion_time

            self.set_state(
                f'FINISHED | progress={self.progress:.3f} m | '
                f'time={elapsed:.2f} s | '
                f'max odom cross-track={self.max_cross_track:.3f} m'
            )
            return

        stale = [
            name
            for name in ('camera', 'imu', 'odom')
            if name not in self.sensor_stamps
            or not 0.0 <= now - self.sensor_stamps[name] <= timeout
        ]

        if stale:
            self.stop()
            self.set_state('Waiting for fresh data: ' + ', '.join(stale))
            self.log_progress(now, goal, 0.0, 0.0, stale)
            return

        remaining = goal - self.progress

        if self.lane_valid:
            self.set_state('Following camera lane')

            turn = (
                0.65 * self.near_error
                + 0.50 * self.far_error
                - 0.20 * self.yaw_rate
            )
            target_speed = cruise / (1.0 + 1.5 * abs(self.near_error))

            if self.end_confirmed:
                target_speed = min(target_speed, 0.10)

        elif self.end_confirmed:
            if self.state != 'Finishing with heading hold':
                self.get_logger().info(
                    f'Camera-to-heading transition at {self.progress:.3f} m; '
                    f'{remaining:.3f} m remaining'
                )

            self.set_state('Finishing with heading hold')

            # Task 1 is straight, so preserve the initial road heading.
            heading_error = angle_difference(self.origin[2], self.yaw)
            turn = 1.2 * heading_error - 0.20 * self.yaw_rate
            target_speed = min(cruise, 0.10)

        else:
            self.stop()
            self.set_state('Stopped: lane lost before tape end was confirmed')
            self.log_progress(now, goal, 0.0, 0.0)
            return

        # Reduce speed near the finish and correct speed using odometry.
        target_speed = min(target_speed, max(0.04, 0.8 * remaining))
        speed_error = target_speed - self.speed

        command = Twist()
        command.linear.x = clamp(
            target_speed + 0.35 * speed_error, 0.0, 0.25
        )
        command.angular.z = clamp(turn, -0.8, 0.8)

        if self.first_motion_time is None:
            self.first_motion_time = now

        self.cmd_pub.publish(command)
        self.log_progress(now, goal, command.linear.x, command.angular.z)


def main():
    rclpy.init()
    node = LaneController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()