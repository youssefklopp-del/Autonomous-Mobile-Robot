#!/usr/bin/env python3
"""USB webcam -> ROS 2 Image using the installed OpenCV and cv_bridge.

Companion to AMR_Vision_Workbench 0.3.0 on Ubuntu 24.04 / ROS 2 Jazzy.
Requires Python's cv2, numpy, rclpy, sensor_msgs and cv_bridge, which the
existing workbench checks already exercised. It does not require usb_cam.

Terminal 1, after downloading this file into AMR_Vision_Workbench:
  source /opt/ros/jazzy/setup.bash
  cd ~/Downloads/AMR_Vision_Workbench
  python3 camera_bridge.py --source /dev/video0

Terminal 2:
  source /opt/ros/jazzy/setup.bash
  source ~/Downloads/AMR_Vision_Workbench/ros2_ws/install/setup.bash
  ros2 launch amr_vision vision.launch.py with_camera:=false

Stop either process with Ctrl+C. Close other programs using this webcam.
Images carry HOST RECEIPT stamps after cap.read(), not sensor exposure
timestamps. Camera buffering/USB latency is not measured. The optical frame
name does not estimate or broadcast a camera-to-base transform. CameraInfo
is not published; the current vision node loads its own calibration files.

Validation: capture/error handling was tested with simulated capture objects
on Windows. Python syntax checked. ROS transport and real USB acquisition
for this new script must still be tested on the target Pi.
"""

import argparse
import math
import sys
import cv2 as cv
import numpy as np


class CameraSource:
    """Own and release one OpenCV capture; expose only valid uint8 BGR frames."""

    def __init__(self, source='/dev/video0', width=640, height=480, fps=15.0,
                 fourcc='', capture_factory=None):
        if width <= 0 or height <= 0 or not math.isfinite(fps) or fps <= 0:
            raise ValueError('width, height and fps must be positive and finite')
        if fourcc and len(fourcc) != 4:
            raise ValueError('--fourcc must have exactly four characters')
        self.capture = None
        self.closed = False
        factory = cv.VideoCapture if capture_factory is None else capture_factory
        device = int(source) if str(source).isdigit() else str(source)
        backend = cv.CAP_V4L2 if sys.platform.startswith('linux') else cv.CAP_ANY
        try:
            self.capture = factory(device, backend)
            if not self.capture.isOpened():
                raise RuntimeError(
                    f'Cannot open {source}. Close Cheese/other camera nodes; '
                    'check the device path and camera permissions.')
            if fourcc:
                self.capture.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*fourcc))
            for prop, value in ((cv.CAP_PROP_FRAME_WIDTH, width),
                                (cv.CAP_PROP_FRAME_HEIGHT, height),
                                (cv.CAP_PROP_FPS, fps),
                                (cv.CAP_PROP_BUFFERSIZE, 1)):
                self.capture.set(prop, value)
            # These are requests: the driver may report different actual values.
            self.reported_size = [int(self.capture.get(cv.CAP_PROP_FRAME_WIDTH)),
                                  int(self.capture.get(cv.CAP_PROP_FRAME_HEIGHT))]
            self.reported_fps = float(self.capture.get(cv.CAP_PROP_FPS))
        except BaseException:
            self.close()
            raise

    def read(self):
        if self.closed:
            raise RuntimeError('Camera source is closed')
        ok, frame = self.capture.read()
        if not ok or frame is None or frame.size == 0:
            raise RuntimeError('Camera read failed/disconnected; image publication stopped')
        if frame.dtype != np.uint8:
            raise RuntimeError('Camera returned unsupported pixel type; uint8 required')
        if frame.ndim == 2:
            frame = cv.cvtColor(frame, cv.COLOR_GRAY2BGR)
        elif frame.ndim == 3 and frame.shape[2] == 4:
            frame = cv.cvtColor(frame, cv.COLOR_BGRA2BGR)
        elif frame.ndim != 3 or frame.shape[2] != 3:
            raise RuntimeError('Camera returned an unsupported image shape')
        return np.ascontiguousarray(frame)

    def close(self):
        if not self.closed:
            self.closed = True
            if self.capture is not None:
                self.capture.release()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--source', default='/dev/video0')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=float, default=15.0)
    parser.add_argument('--fourcc', default='', help='Optional advertised format, e.g. MJPG')
    parser.add_argument('--topic', default='/camera/image_raw')
    parser.add_argument('--frame-id', default='camera_optical_frame')
    args = parser.parse_args(argv)
    if not args.topic or not args.frame_id:
        parser.error('topic and frame-id must be nonempty')

    # Lazy imports keep camera I/O testable without a ROS installation.
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge

    node = None
    camera = None
    rclpy.init(args=[])
    try:
        node = Node('amr_opencv_camera')
        bridge = CvBridge()
        camera = CameraSource(args.source, args.width, args.height, args.fps, args.fourcc)
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        publisher = node.create_publisher(Image, args.topic, qos)
        node.get_logger().info(
            f'Camera opened: {args.source}; driver reports {camera.reported_size} '
            f'at {camera.reported_fps:.2f} FPS. Publishing {args.topic}. '
            'Timestamp=HOST_RECEIPT, not exposure. Ctrl+C stops.')
        counts = [0]

        def publish_frame():
            frame = camera.read()
            receipt_stamp = node.get_clock().now().to_msg()
            msg = bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            msg.header.stamp = receipt_stamp
            msg.header.frame_id = args.frame_id
            publisher.publish(msg)
            counts[0] += 1
            if counts[0] == 1:
                actual_size = [frame.shape[1], frame.shape[0]]
                node.get_logger().info(f'First image published; actual size={actual_size}')
                if actual_size != [args.width, args.height]:
                    node.get_logger().warning(
                        'Actual size differs from request; calibration and ROI must match actual images.')

        # Separate camera process: a blocked USB read does not block the vision
        # process's watchdog. That watchdog/controller still need target tests.
        node.create_timer(1.0 / args.fps, publish_frame)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if camera is not None:
            camera.close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, ValueError, ImportError, cv.error) as error:
        print(f'ERROR: {error}', file=sys.stderr)
        sys.exit(1)
