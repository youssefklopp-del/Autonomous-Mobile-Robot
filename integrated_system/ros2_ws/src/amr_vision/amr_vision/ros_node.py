"""Jazzy adapter: Image in, perception/invalid status out; no motor commands."""
from copy import deepcopy
import math
import time
import cv2 as cv
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Header,String
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge,CvBridgeError
from amr_vision_msgs.msg import LaneEstimate
from .core import Pipeline,Settings,invalid


class VisionNode(Node):
    def __init__(self):
        super().__init__('amr_vision')
        self.declare_parameter('config_file','')
        self.declare_parameter('image_topic','/camera/image_raw')
        self.declare_parameter('publish_debug',True)
        # live_view: overlay period (s); live_view.py sets 0.2 while it runs, 1 s otherwise
        self.declare_parameter('debug_period',1.0)
        path=self.get_parameter('config_file').value
        self.pipeline=Pipeline(Settings.from_file(path) if path else Settings())
        self.bridge=CvBridge();self.last_arrival=None;self.last_header=Header();self.last_debug=-1e9;self.blocked=False
        self.pub=self.create_publisher(LaneEstimate,'/vision/lane',10)
        self.overlay_pub=self.create_publisher(Image,'/vision/overlay',1)
        self.mask_pub=self.create_publisher(Image,'/vision/mask',1)
        qos=QoSProfile(depth=1,history=HistoryPolicy.KEEP_LAST,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub=self.create_subscription(Image,self.get_parameter('image_topic').value,self.on_image,qos)
        self.target_sub=self.create_subscription(String,'/vision/target_lane',self.on_target,10)
        self.hint_time=None;self.hint_value=None
        self.hint_sub=self.create_subscription(PointStamped,'/vision/tracking_hint',self.on_hint,10)
        self.watchdog_clock=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(max(.05,self.pipeline.settings.timeout_s/2),self.watchdog,clock=self.watchdog_clock)
        self.get_logger().info('Vision started: profile='+self.pipeline.settings.profile+'; bench calibration is not robot validation.')

    def on_target(self,msg):
        try:self.pipeline.set_target(msg.data);self.blocked=False
        except ValueError:
            self.blocked=True
            self.publish_result(invalid('invalid_target_lane',self.pipeline.settings))
            self.get_logger().warning('Rejected target lane: use single, left, right or tracked')

    def on_hint(self,msg):
        stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        age=(self.get_clock().now().nanoseconds-stamp)/1e9
        if msg.header.frame_id=='base_link' and math.isfinite(msg.point.y) and 0<=age<=.6:
            self.hint_time=time.monotonic()-age;self.hint_value=msg.point.y
        else:
            self.hint_time=None;self.hint_value=None

    def on_image(self,msg):
        self.last_arrival=time.monotonic();self.last_header=deepcopy(msg.header)
        self.pipeline.tracking_hint=self.hint_value if self.hint_time is not None and time.monotonic()-self.hint_time<=.6 else None
        stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if self.blocked:
            self.publish_result(invalid('invalid_target_lane',self.pipeline.settings,stamp));return
        try:
            frame=self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
            result,overlay,mask=self.pipeline.process(frame,stamp,self.get_clock().now().nanoseconds)
            self.publish_result(result)
            if self.get_parameter('publish_debug').value and time.monotonic()-self.last_debug>=self.get_parameter('debug_period').value:
                for pub,im,encoding in [(self.overlay_pub,overlay,'bgr8'),(self.mask_pub,mask,'mono8')]:
                    out=self.bridge.cv2_to_imgmsg(im,encoding=encoding);out.header=deepcopy(msg.header);pub.publish(out)
                self.last_debug=time.monotonic()
        except (ValueError,KeyError,cv.error,CvBridgeError) as error:
            self.pipeline.smooth=None
            self.publish_result(invalid('frame_or_calibration_error',self.pipeline.settings,stamp))
            self.get_logger().error(str(error),throttle_duration_sec=3)

    def publish_result(self,result):
        msg=LaneEstimate();msg.header=deepcopy(self.last_header)
        msg.image_frame_id=self.last_header.frame_id
        msg.header.frame_id=result['frame_id'] if result['metric_valid'] else self.last_header.frame_id
        msg.published_stamp=self.get_clock().now().to_msg()
        for name in ('valid','metric_valid','control_ready','reason','metric_reason','confidence_kind','target_lane','mapping_scope','mapping_id','profile','mount_id'):
            setattr(msg,name,result[name])
        for name in ('confidence','lateral_error_px','sample_row_px','heading_image_rad','lateral_error_m','heading_error_rad','lane_width_m','lookahead_m','processing_ms','source_age_s'):
            value=result.get(name)
            setattr(msg,name,float(value) if value is not None and math.isfinite(float(value)) else float('nan'))
        for name in ('boundary_count','boundary_rows','sampled_rows'):setattr(msg,name,int(result[name]))
        self.pub.publish(msg)

    def watchdog(self):
        if self.last_arrival is None or time.monotonic()-self.last_arrival>self.pipeline.settings.timeout_s:
            stamp=self.last_header.stamp.sec*1_000_000_000+self.last_header.stamp.nanosec
            self.publish_result(self.pipeline.timeout(stamp))


def main(args=None):
    rclpy.init(args=args);node=None
    try:
        node=VisionNode();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
