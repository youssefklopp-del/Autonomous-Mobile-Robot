"""Packaged OpenCV camera bridge; no usb_cam dependency."""
import json
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from .camera_source import CameraSource


class CameraNode(Node):
    def __init__(self):
        super().__init__('amr_opencv_camera')
        self.declare_parameter('config_file', '')
        c = json.loads(Path(self.get_parameter('config_file').value).read_text())['camera']
        self.camera = CameraSource(c['source'], c['width'], c['height'], c['fps'], c['fourcc'])
        self.bridge = CvBridge()
        self.frame_id = 'camera_optical_frame'
        self.pub = self.create_publisher(Image, '/camera/image_raw',
                                        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.timer = self.create_timer(1/c['fps'], self.tick)
        self.get_logger().info('Camera ready; stamp=host receipt, not exposure; size='+str(self.camera.reported_size))

    def tick(self):
        frame = self.camera.read()
        m = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame_id
        self.pub.publish(m)


def main():
    rclpy.init(); node = None
    try:
        node = CameraNode(); rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.camera.close(); node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
