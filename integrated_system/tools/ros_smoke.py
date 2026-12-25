"""Target-side ROS smoke test. Run after sourcing Jazzy and this workspace.

Uses synthetic images on isolated /amr_vision_smoke topics; opens no camera.
This script was statically checked on Windows; execution requires real ROS 2.
"""
import argparse
from pathlib import Path
import time
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from amr_vision_msgs.msg import LaneEstimate
from cv_bridge import CvBridge
from amr_vision.cli import scene
from amr_vision.ros_node import VisionNode


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',required=True)
    args=parser.parse_args()
    remaps=['--ros-args','-p','config_file:='+str(Path(args.config).resolve()),'-p','publish_debug:=false']
    for topic in ('/camera/image_raw','/vision/lane','/vision/target_lane','/vision/overlay','/vision/mask'):
        remaps.extend(['-r',topic+':=/amr_vision_smoke'+topic])
    rclpy.init(args=remaps)
    vision=None;probe=None;executor=SingleThreadedExecutor();received=[];bridge=CvBridge()
    try:
        vision=VisionNode();probe=Node('amr_vision_smoke_probe')
        camera=probe.create_publisher(Image,'/camera/image_raw',10)
        target=probe.create_publisher(String,'/vision/target_lane',10)
        subscriber=probe.create_subscription(LaneEstimate,'/vision/lane',received.append,10)
        executor.add_node(vision);executor.add_node(probe)

        def spin_for(seconds):
            deadline=time.monotonic()+seconds
            while time.monotonic()<deadline:executor.spin_once(timeout_sec=.02)

        def image(frame,age_s=0):
            msg=bridge.cv2_to_imgmsg(frame,encoding='bgr8')
            msg.header.frame_id='smoke_camera_optical_frame'
            msg.header.stamp=(probe.get_clock().now()-Duration(seconds=age_s)).to_msg()
            camera.publish(msg)

        def expect(label,predicate,send=None,seconds=3):
            received.clear();deadline=time.monotonic()+seconds;last_send=-1e9
            while time.monotonic()<deadline:
                if send is not None and time.monotonic()-last_send>.1:
                    send();last_send=time.monotonic()
                executor.spin_once(timeout_sec=.02)
                if any(predicate(msg) for msg in received):
                    print('PASS',label);return
            observed=[(msg.valid,msg.metric_valid,msg.reason,msg.target_lane) for msg in received[-5:]]
            raise RuntimeError(f'{label} failed; recent output={observed}')

        spin_for(.6)
        expect('synthetic image -> valid metric bench output',lambda m:m.valid and m.metric_valid and not m.control_ready and m.header.frame_id=='synthetic_ground',lambda:image(scene()))
        expect('no images -> invalid timeout',lambda m:not m.valid and m.reason=='image_timeout',seconds=3)
        expect('missing lane -> invalid',lambda m:not m.valid and m.reason=='insufficient_boundaries',lambda:image(scene(boundaries=0)))
        expect('old source stamp -> stale rejection',lambda m:not m.valid and m.reason=='stale_image',lambda:image(scene(),age_s=2))
        command=String();command.data='left'
        def send_left():
            target.publish(command);image(scene(boundaries=3))
        expect('requested left pair -> valid selected lane',lambda m:m.valid and m.target_lane=='left' and m.lateral_error_m>.15,send_left)
        print('ROS_SMOKE_PASS: synthetic transport only; USB camera and vehicle checks still required.')
    finally:
        if vision is not None:executor.remove_node(vision);vision.destroy_node()
        if probe is not None:executor.remove_node(probe);probe.destroy_node()
        executor.shutdown()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
