#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range


def clamp(value, low, high):
    return max(low, min(high, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def stamp_seconds(msg):
    stamp = msg.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


class Task2Controller(Node):
    def __init__(self):
        super().__init__("task2_controller")

        defaults = {
            "cruise_speed": 0.16,
            "change_speed": 0.11,
            "trigger_distance": 0.76,
            "change_length": 0.78,
            "lane_spacing": 0.42,
            "goal_distance": 10.0,
            "sensor_timeout": 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.cruise = self.get_parameter("cruise_speed").value
        self.shift_speed = self.get_parameter("change_speed").value
        self.trigger = self.get_parameter("trigger_distance").value
        self.length = self.get_parameter("change_length").value
        self.spacing = self.get_parameter("lane_spacing").value
        self.goal = self.get_parameter("goal_distance").value
        self.timeout = self.get_parameter("sensor_timeout").value

        self.command = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(
            Vector3Stamped, "/task2/lane_error", self.on_lane,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Range, "/ultrasonic/range", self.on_range, qos_profile_sensor_data,
        )
        self.create_subscription(
            Imu, "/imu/data", self.on_imu, qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry, "/odom", self.on_odom, qos_profile_sensor_data,
        )

        self.state = "FOLLOW"
        self.changes = 0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.rate = 0.0
        self.speed = 0.0
        self.raw_x = 0.0
        self.raw_y = 0.0

        self.imu_t = None
        self.odom_t = None
        self.prev_heading = 0.0
        self.last_seen = {}
        self.distance = math.inf
        self.ultrasonic_ok = False
        self.near = 0.0
        self.far = 0.0
        self.lane_ok = False
        self.last_centered_x = None

        self.shift_x = 0.0
        self.shift_y = 0.0
        self.target_y = 0.0
        self.ultrasonic_rearmed = True
        self.start_t = None
        self.last_log = -math.inf
        self.wait_reason = ""
        self.timer = self.create_timer(0.05, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, v=0.0, w=0.0):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.command.publish(msg)

    def stop(self, reason):
        if self.state in ("STOPPED", "FINISHED"):
            return
        self.state = "STOPPED"
        self.send()
        self.get_logger().error(f"STOPPED | {reason}")

    def on_lane(self, msg):
        self.last_seen["camera"] = stamp_seconds(msg)
        self.near = msg.vector.x
        self.far = msg.vector.y
        self.lane_ok = (
            msg.vector.z > 0.5
            and math.isfinite(self.near)
            and math.isfinite(self.far)
        )
        if (
            self.state == "FOLLOW"
            and self.changes == 2
            and self.lane_ok
            and abs(self.near) <= 0.12
            and abs(self.far) <= 0.15
        ):
            self.last_centered_x = self.x

    def on_range(self, msg):
        distance = msg.range
        self.last_seen["ultrasonic"] = stamp_seconds(msg)
        limits_ok = (
            math.isfinite(msg.min_range) and math.isfinite(msg.max_range)
            and 0 < msg.min_range < msg.max_range
            and msg.max_range > self.trigger + 0.12
        )
        self.ultrasonic_ok = (
            msg.radiation_type == Range.ULTRASOUND
            and limits_ok
            and (
                distance in (math.inf, -math.inf)
                or math.isfinite(distance)
                and msg.min_range <= distance <= msg.max_range
            )
        )
        # A below-minimum echo must trigger the existing close-obstacle stop.
        self.distance = 0.0 if distance == -math.inf else distance
        if self.state == "FOLLOW" and self.ultrasonic_ok and self.distance > self.trigger + 0.12:
            self.ultrasonic_rearmed = True

    def on_imu(self, msg):
        t = stamp_seconds(msg)
        # On this AMR, a positive left turn appears on the IMU's local +Y.
        rate = msg.angular_velocity.y
        if not math.isfinite(rate):
            self.stop("Invalid IMU angular velocity")
            return

        if self.imu_t is not None:
            dt = t - self.imu_t
            if dt == 0:
                return
            if dt < 0 or (dt > self.timeout and self.start_t is not None):
                self.stop("IMU timestamps interrupted; restart from the spawn pose")
                return
            if dt <= self.timeout:
                self.yaw = wrap(self.yaw + 0.5 * (self.rate + rate) * dt)

        self.rate = rate
        self.imu_t = t
        self.last_seen["imu"] = t

    def on_odom(self, msg):
        t = stamp_seconds(msg)
        v = msg.twist.twist.linear.x
        self.raw_x = msg.pose.pose.position.x
        self.raw_y = msg.pose.pose.position.y
        if self.imu_t is None:
            return
        if not math.isfinite(v):
            self.stop("Invalid wheel speed")
            return

        lag = t - self.imu_t
        if abs(lag) > min(0.20, self.timeout):
            return
        heading = wrap(self.yaw + self.rate * lag)

        if self.odom_t is not None:
            dt = t - self.odom_t
            if dt == 0:
                return
            if dt < 0 or (dt > self.timeout and self.start_t is not None):
                self.stop("Odometry timestamps interrupted; restart from spawn")
                return
            if dt <= self.timeout:
                self.x += 0.5 * dt * (
                    self.speed * math.cos(self.prev_heading)
                    + v * math.cos(heading)
                )
                self.y += 0.5 * dt * (
                    self.speed * math.sin(self.prev_heading)
                    + v * math.sin(heading)
                )

        self.speed = v
        self.prev_heading = heading
        self.odom_t = t
        self.last_seen["odom"] = t

    def start_shift(self):
        self.shift_x = self.x
        self.shift_y = self.y
        self.target_y = self.spacing if self.changes == 0 else 0.0
        self.state = "SHIFT"
        self.ultrasonic_rearmed = False
        direction = "LEFT" if self.changes == 0 else "RIGHT"
        self.get_logger().info(
            f"OBSTACLE {self.changes + 1} DETECTED | ultrasonic={self.distance:.3f} m "
            f"| x={self.x:.3f} m | changing {direction}"
        )

    def shift_command(self):
        # Smooth lateral path with zero slope at both ends.
        u = clamp((self.x - self.shift_x) / self.length, 0.0, 1.0)
        dy = self.target_y - self.shift_y
        ref_y = self.shift_y + dy * (3 * u**2 - 2 * u**3)
        slope = dy * 6 * u * (1 - u) / self.length
        second = dy * (6 - 12 * u) / self.length**2 if u < 1 else 0.0
        curvature = second / (1 + slope**2) ** 1.5
        heading = math.atan(slope) + math.atan2(ref_y - self.y, 0.20)
        omega = self.shift_speed * curvature + 2.2 * wrap(heading - self.yaw)

        if u >= 1 and abs(self.target_y - self.y) < 0.055 and abs(self.yaw) < 0.15:
            self.changes += 1
            self.state = "FOLLOW"
            self.get_logger().info(
                f"LANE CHANGE {self.changes} COMPLETE | "
                f"x={self.x:.3f} m | y_track={self.y:+.3f} m"
            )
        elif self.x - self.shift_x > self.length + 0.55:
            self.stop("Lane change did not settle")
            return 0.0, 0.0

        return self.shift_speed, clamp(omega, -1.25, 1.25)

    def approach_speed(self, maximum):
        remaining = max(0.0, self.goal - self.x)
        return min(maximum, max(0.025, 0.55 * remaining))

    def follow_command(self):
        if self.changes < 2 and self.ultrasonic_rearmed and self.distance <= self.trigger:
            self.start_shift()
            return self.shift_command()

        if self.lane_ok:
            limit = self.cruise if self.changes < 2 else min(self.cruise, 0.10)
            omega = 0.65 * self.near + 0.50 * self.far - 0.20 * self.rate
            return self.approach_speed(limit), clamp(omega, -0.75, 0.75)

        # Permit the short blind finish only after both changes and a
        # recently centered right-lane image, close to the end of the tape.
        if (
            self.changes == 2
            and self.last_centered_x is not None
            and 0 <= self.x - self.last_centered_x <= 0.20
            and 0 <= self.goal - self.x <= 0.85
            and abs(self.yaw) <= math.radians(10)
        ):
            self.state = "FINISH_STRAIGHT"
            self.get_logger().info(
                f"RIGHT LANE IMAGE LOST | x={self.x:.3f} m | "
                f"last centered at {self.last_centered_x:.3f} m | IMU heading hold"
            )
            return self.finish_command()

        return 0.0, 0.0

    def finish_command(self):
        omega = -1.8 * self.yaw - 0.12 * self.rate
        return self.approach_speed(0.075), clamp(omega, -0.35, 0.35)

    def tick(self):
        if self.state in ("FINISHED", "STOPPED"):
            self.send()
            return

        now = self.now()
        missing = [
            name for name in ("camera", "ultrasonic", "imu", "odom")
            if name not in self.last_seen
            or not -0.15 <= now - self.last_seen[name] <= self.timeout
        ]
        reason = ""
        if missing:
            reason = "Waiting for fresh " + ", ".join(missing)
        elif not self.ultrasonic_ok:
            reason = "Waiting for a valid ultrasonic range"
        if reason:
            self.send()
            if reason != self.wait_reason:
                self.get_logger().warn(reason)
            self.wait_reason = reason
            return
        self.wait_reason = ""

        if self.distance < 0.15:
            self.stop(f"Obstacle too close: {self.distance:.3f} m")
            return

        if self.state == "SETTLING":
            self.send()
            if abs(self.speed) <= 0.012 and abs(self.rate) <= 0.035:
                self.state = "FINISHED"
                self.get_logger().info(
                    f"FINISHED | x_track={self.x:.3f} m | "
                    f"y_track={self.y:+.3f} m | "
                    f"yaw_imu={math.degrees(self.yaw):+.2f} deg | "
                    f"time={now - self.start_t:.2f} s | changes={self.changes}"
                )
            return

        if self.x >= self.goal:
            centered_at_end = (
                self.last_centered_x is not None
                and 0 <= self.x - self.last_centered_x <= 0.90
            )
            if (
                self.changes == 2
                and centered_at_end
                and abs(self.y) <= 0.10
                and abs(self.yaw) <= math.radians(6)
            ):
                self.state = "SETTLING"
                self.send()
            else:
                self.stop(
                    f"Goal reached outside finish checks | changes={self.changes} "
                    f"| centered={centered_at_end} | y_track={self.y:+.3f} m "
                    f"| yaw_imu={math.degrees(self.yaw):+.2f} deg"
                )
            return

        if self.state == "SHIFT":
            v, w = self.shift_command()
        elif self.state == "FINISH_STRAIGHT":
            v, w = self.finish_command()
        else:
            v, w = self.follow_command()

        if self.start_t is None and v > 0:
            self.start_t = now
        self.send(v, w)

        if now - self.last_log >= 1.0:
            self.last_log = now
            ultrasonic = "clear/inf" if math.isinf(self.distance) else f"{self.distance:.3f} m"
            vision = (
                f"near={self.near:+.3f},far={self.far:+.3f}"
                if self.lane_ok else "no lane"
            )
            self.get_logger().info(
                f"PROGRESS | state={self.state} | changes={self.changes} "
                f"| x_track={self.x:.2f}/{self.goal:.2f} m "
                f"| y_track={self.y:+.3f} m | y_odom={self.raw_y:+.3f} m "
                f"| yaw_imu={math.degrees(self.yaw):+.1f} deg "
                f"| v={self.speed:.2f} | cmd_v={v:.2f} "
                f"| ultrasonic={ultrasonic} | vision={vision}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = Task2Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.send()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()