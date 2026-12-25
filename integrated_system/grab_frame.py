import time, rclpy, cv2
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
rclpy.init(); n = rclpy.create_node('grab_frame'); got = []
n.create_subscription(Image, '/camera/image_raw', lambda m: got.append(m), qos_profile_sensor_data)
end = time.time() + 10
while not got and time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
if not got: raise SystemExit('no image from /camera/image_raw (is run_on_pi.sh running?)')
cv2.imwrite('calibration/robot_raw2.png', CvBridge().imgmsg_to_cv2(got[-1], 'bgr8')); print('saved')
