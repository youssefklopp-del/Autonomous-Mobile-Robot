#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class Publisher(Node):
    def __init__(self):
        super().__init__('amr_zero_joint_state_publisher')
        self.declare_parameter('animate', False)
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.start = self.get_clock().now()
        self.create_timer(0.05, self.tick)
    def tick(self):
        animate = self.get_parameter('animate').get_parameter_value().bool_value
        t = (self.get_clock().now() - self.start).nanoseconds * 1e-9
        q = 2.0 * t if animate else 0.0
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['left_wheel_joint', 'right_wheel_joint']
        msg.position = [q, q]
        self.pub.publish(msg)

def main():
    rclpy.init(); node = Publisher()
    try: rclpy.spin(node)
    finally: node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
