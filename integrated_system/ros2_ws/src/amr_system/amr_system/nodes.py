"""ROS 2 adapters. Each hardware-sensitive loop runs in its own process."""
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistStamped, PointStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster
from amr_vision_msgs.msg import LaneEstimate
from amr_robot_msgs.msg import RobotState
from .control import Config, Controller, Lane, Sensors
from .driver import Driver, SerialTransport
from .mock import MockTransport
from .odometry import Geometry, Estimator


def stamp_seconds(stamp):
    return stamp.sec+stamp.nanosec/1e9


def load(node):
    node.declare_parameter('config_file', '')
    node.declare_parameter('mode', 'mock')
    mode = node.get_parameter('mode').value
    if mode not in ('mock', 'bench', 'hardware'):
        raise ValueError('mode must be mock, bench or hardware')
    path = node.get_parameter('config_file').value
    if not path:
        raise ValueError('config_file is required')
    value = json.loads(Path(path).read_text(encoding='utf-8'))
    if value['mode'] != mode:
        raise ValueError('Launch mode must match configuration mode')
    # A launch override cannot turn a synthetic profile into a physical profile.
    c = Config(**value['controller'])
    c.physical = mode == 'hardware'
    return value, mode, c.validate(), Geometry(**value['geometry']).validate()


def steady_timer(node, period, callback):
    clock = Clock(clock_type=ClockType.STEADY_TIME)
    return node.create_timer(period, callback, clock=clock)


class DriverNode(Node):
    def __init__(self):
        super().__init__('amr_driver')
        self.cfg, self.mode, c, g = load(self)
        self.physical = self.mode == 'hardware'
        d = self.cfg['driver']
        if self.physical:
            if not c.hardware_verified:
                raise ValueError('Complete the hardware configuration checklist before opening serial')
            transport = SerialTransport(d['port'], d['baudrate'])
        else:
            transport = MockTransport(g, c.task, c.obstacle_sensor, c.ir_min_detection_m)
        self.driver = Driver(transport, self.physical, c.hardware_verified, time.monotonic(),
                             d['command_timeout_s'], d['feedback_timeout_s'], d['max_v_mps'], d['max_w_radps'])
        self.estimator = Estimator(g)
        self.front_x = c.front_sensor_x
        self.publish_mock_lane = self.mode == 'mock'
        self.target = 'right' if c.task == 2 else 'single'
        self.hint = None
        self.hint_time = -math.inf
        self.last_lane_publish = -math.inf
        self.mock_lane_valid = True
        self.mock_epoch = time.monotonic()
        self.last_source_stamp = -math.inf
        self.state_pub = self.create_publisher(RobotState, '/robot/state', 10)
        self.status_pub = self.create_publisher(String, '/driver/status', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', qos_profile_sensor_data)
        self.range_pub = self.create_publisher(Range, '/sensors/front_range', qos_profile_sensor_data)
        self.ir_pub = self.create_publisher(Bool, '/sensors/front_ir', 10)
        self.mock_lane_pub = self.create_publisher(LaneEstimate, '/vision/lane', 10) if self.publish_mock_lane else None
        self.tf = TransformBroadcaster(self)
        self.create_subscription(TwistStamped, '/control/cmd_vel', self.on_command, 1)
        self.create_subscription(Bool, '/system/enable', self.on_enable, 10)
        self.create_subscription(String, '/vision/target_lane', self.on_target, 10)
        self.create_subscription(PointStamped, '/vision/tracking_hint', self.on_hint, 10)
        if self.mode == 'mock':
            self.create_subscription(String, '/mock/fault', self.on_mock_fault, 10)
        self.timer = steady_timer(self, 0.02, self.tick)

    def on_enable(self, msg):
        armed = self.driver.arm(msg.data, time.monotonic())
        self.get_logger().info('Driver armed='+str(armed))

    def on_mock_fault(self, msg):
        p = self.driver.transport
        if msg.data == 'feedback_loss':p.drop_feedback = True
        elif msg.data == 'esp_reboot':p.boot_id = 'software-reboot'
        elif msg.data == 'estop':p.estop = True
        elif msg.data == 'vision_loss':self.mock_lane_valid = False

    def on_target(self, msg):
        self.target = msg.data

    def on_hint(self, msg):
        self.hint = msg.point.y
        self.hint_time = time.monotonic()

    def on_command(self, msg):
        stamp = stamp_seconds(msg.header.stamp)
        age = self.get_clock().now().nanoseconds/1e9-stamp
        unused = (msg.twist.linear.y, msg.twist.linear.z, msg.twist.angular.x, msg.twist.angular.y)
        if (msg.header.frame_id != 'base_link' or not 0 <= age <= 0.2
                or stamp <= self.last_source_stamp or any(x != 0 for x in unused)):
            if not self.driver.armed:
                return  # disarmed_ignore: a late command while disarmed moves nothing; do not latch a fault
            self.driver.fault = 'invalid_or_stale_ros_command'
            self.driver.armed = False
            return
        self.last_source_stamp = stamp
        self.driver.set_command(msg.twist.linear.x, msg.twist.angular.z, time.monotonic())

    def tick(self):
        now = time.monotonic()
        if not self.physical:
            self.driver.transport.advance(now-self.mock_epoch)
        frames = self.driver.tick(now)
        if frames:
            f = frames[-1]
            try:
                self.estimator.update(f['sample_ms']/1000, f['left_ticks'], f['right_ticks'], f['gyro_z_radps'])
                self.publish_state(f, now)
            except ValueError as error:
                self.driver.fault = 'odometry_error:'+str(error)
                self.driver.armed = False
        status = dict(mode=self.mode, ready=self.driver.ready(now), armed=self.driver.armed,
                      fault=self.driver.fault, bad_frames=self.driver.bad_frames,
                      feedback_age_s=None if not math.isfinite(self.driver.last_feedback) else now-self.driver.last_feedback)
        out = String(); out.data = json.dumps(status, allow_nan=False)
        self.status_pub.publish(out)
        if self.mock_lane_pub and now-self.last_lane_publish >= 1/15:
            self.last_lane_publish = now
            p = self.driver.transport
            # Infer requested world lane from the geometric hint. The mock does
            # not claim to exercise image processing; bench mode does that.
            index = 0
            if self.target == 'left':
                index = 1
            elif self.target == 'tracked' and self.hint is not None and now-self.hint_time < 0.35:
                lane_world_y = p.y+math.cos(p.yaw)*(self.hint+0.4*math.tan(p.yaw))
                index = round(lane_world_y/0.4)
            l = p.lane(now, self.target, index)
            m = LaneEstimate()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'synthetic_ground'
            m.published_stamp = m.header.stamp
            m.valid = m.metric_valid = self.mock_lane_valid
            m.control_ready = False
            m.confidence = l.confidence
            m.lateral_error_m, m.heading_error_rad = l.lateral, l.heading
            m.lookahead_m = m.lane_width_m = 0.4
            m.target_lane = self.target
            m.mapping_scope = 'synthetic'
            m.mount_id = m.mapping_id = 'software_mock'
            m.reason = m.metric_reason = 'software_mock_not_camera'
            self.mock_lane_pub.publish(m)

    def publish_state(self, f, now):
        e = self.estimator
        stamp_ns = self.get_clock().now().nanoseconds-1_000_000*(f['uptime_ms']-f['sample_ms'])
        stamp = Time(sec=stamp_ns//1_000_000_000, nanosec=stamp_ns%1_000_000_000)
        s = RobotState()
        s.header.stamp = stamp; s.header.frame_id = 'odom'
        s.x_m, s.y_m, s.yaw_rad = e.x, e.y, e.yaw
        s.v_mps, s.w_radps = e.v, e.w
        s.gyro_z_radps = float(f['gyro_z_radps'])-e.g.gyro_bias_radps-e.auto_bias  # auto_bias
        s.front_m = float(f['front_m']) if f['front_m'] is not None else float('nan')
        s.sensor_kind, s.obstacle_detected, s.obstacle_valid = f['sensor_kind'], f['obstacle_detected'], f['obstacle_valid']
        s.imu_valid, s.range_valid, s.estop = f['imu_valid'], f['range_valid'], f['estop']
        s.link_ready, s.driver_armed, s.physical = self.driver.ready(now), self.driver.armed, self.physical
        s.fault = self.driver.fault or f['fault']
        s.boot_id, s.feedback_seq, s.ack_seq = f['boot_id'], f['seq'], f['ack']
        self.state_pub.publish(s)
        od = Odometry(); od.header = s.header; od.child_frame_id = 'base_link'
        od.pose.pose.position.x, od.pose.pose.position.y = e.x, e.y
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = math.sin(e.yaw/2), math.cos(e.yaw/2)
        od.twist.twist.linear.x, od.twist.twist.angular.z = e.v, e.w
        # Provisional covariance values: characterize and replace after measurements.
        for i, val in ((0, 0.0025), (7, 0.0025), (14, 1e6), (21, 1e6), (28, 1e6), (35, 0.01)):
            od.pose.covariance[i] = val
            od.twist.covariance[i] = val
        self.odom_pub.publish(od)
        tf = TransformStamped(); tf.header = s.header; tf.child_frame_id = 'base_link'
        tf.transform.translation.x, tf.transform.translation.y = e.x, e.y
        tf.transform.rotation = od.pose.pose.orientation
        self.tf.sendTransform(tf)
        imu = Imu(); imu.header.stamp = stamp; imu.header.frame_id = 'imu_link'
        imu.orientation_covariance[0] = -1.0  # Raw gyro only, no absolute orientation claim.
        imu.angular_velocity.z = float(f['gyro_z_radps'])
        imu.angular_velocity_covariance[0] = imu.angular_velocity_covariance[4] = 1e6
        imu.angular_velocity_covariance[8] = 0.0025
        imu.linear_acceleration_covariance[0] = -1.0
        self.imu_pub.publish(imu)
        r = Range(); r.header.stamp = stamp; r.header.frame_id = 'front_range_link'
        r.radiation_type = Range.ULTRASOUND; r.field_of_view = 0.26
        r.min_range = 0.02; r.max_range = 4.0
        r.range = s.front_m if s.range_valid else float('nan')
        if s.sensor_kind == 'range':
            self.range_pub.publish(r)
        else:
            ir = Bool(); ir.data = s.obstacle_detected; self.ir_pub.publish(ir)


class ControlNode(Node):
    def __init__(self):
        super().__init__('amr_control')
        self.cfg, self.mode, c, _ = load(self)
        self.control = Controller(c)
        self.last_lane_stamp = -math.inf
        self.cmd_pub = self.create_publisher(TwistStamped, '/control/cmd_vel', 1)
        self.target_pub = self.create_publisher(String, '/vision/target_lane', 10)
        self.hint_pub = self.create_publisher(PointStamped, '/vision/tracking_hint', 10)
        self.status_pub = self.create_publisher(String, '/control/status', 10)
        self.create_subscription(LaneEstimate, '/vision/lane', self.on_lane, 10)
        self.create_subscription(RobotState, '/robot/state', self.on_state, 10)
        self.create_subscription(Bool, '/system/enable', self.on_enable, 10)
        self.timer = steady_timer(self, 0.05, self.tick)
        self.get_logger().info('Controller disarmed; mode='+self.mode)

    def on_enable(self, msg):
        self.control.enable(msg.data, time.monotonic())
        self.last_lane_stamp = -math.inf

    def on_state(self, m):
        now = time.monotonic()
        age = self.get_clock().now().nanoseconds/1e9-stamp_seconds(m.header.stamp)
        if m.header.frame_id != 'odom' or m.physical != (self.mode == 'hardware') or not 0 <= age <= 0.25:
            self.control.fail('state_frame_profile_or_stamp_mismatch')
            return
        s = Sensors(now-age, m.x_m, m.y_m, m.yaw_rad, m.gyro_z_radps, m.front_m,
                    m.range_valid, m.estop, m.fault, m.link_ready, m.imu_valid,
                    m.sensor_kind, m.obstacle_detected, m.obstacle_valid)
        self.control.set_sensors(s)

    def on_lane(self, m):
        now = time.monotonic()
        stamp = stamp_seconds(m.header.stamp)
        age = self.get_clock().now().nanoseconds/1e9-stamp
        s = self.control.sensors
        valid = m.valid and stamp > self.last_lane_stamp
        if stamp > self.last_lane_stamp:
            self.last_lane_stamp = stamp
        l = Lane(now, age, valid, m.metric_valid, m.control_ready, m.confidence,
                 m.lateral_error_m-self.cfg.get('camera', {}).get('lateral_offset_m', 0.0),  # cam_offset: mount bias
                 m.heading_error_rad-self.cfg.get('camera', {}).get('heading_offset_rad', 0.0),
                 m.lookahead_m, m.lane_width_m,
                 m.header.frame_id, m.mapping_scope, m.target_lane, m.mount_id, m.mapping_id,
                 s.x if s else 0.0, s.y if s else 0.0, s.yaw if s else 0.0)
        self.control.set_lane(l)

    def tick(self):
        cmd = self.control.tick(time.monotonic())
        t = TwistStamped(); t.header.stamp = self.get_clock().now().to_msg(); t.header.frame_id = 'base_link'
        t.twist.linear.x, t.twist.angular.z = cmd.v, cmd.w
        self.cmd_pub.publish(t)
        target = String(); target.data = cmd.target; self.target_pub.publish(target)
        if cmd.hint is not None and math.isfinite(cmd.hint):
            hint = PointStamped(); hint.header = t.header; hint.point.y = cmd.hint + self.cfg["camera"].get("lateral_offset_m", 0.0)  # vision compares raw camera lateral
            self.hint_pub.publish(hint)
        status = dict(state=cmd.state, reason=cmd.reason, task=self.control.c.task,
                      lane_changes=self.control.changes, v_mps=cmd.v, w_radps=cmd.w, mode=self.mode)
        s = String(); s.data = json.dumps(status, allow_nan=False); self.status_pub.publish(s)


def spin(cls):
    rclpy.init(); node = None
    try:
        node = cls(); rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if isinstance(node, DriverNode):
                node.driver.close(time.monotonic())
            if isinstance(node, ControlNode) and rclpy.ok():
                node.control.enable(False, time.monotonic())
                node.tick()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def driver_main():
    spin(DriverNode)


def control_main():
    spin(ControlNode)
