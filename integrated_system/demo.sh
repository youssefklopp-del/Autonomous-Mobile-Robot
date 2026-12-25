#!/usr/bin/env bash
# demo.sh — show readings to the TA.  Usage: bash demo.sh <command>
#   status      which ROS nodes run + driver status (ready / armed / fault)
#   topics      list every ROS topic and the rate of the main ones
#   robot       live robot state: position x,y, heading, gyro, ultrasonic (Ctrl+C to stop)
#   ultrasonic  live front distance from the HC-SR04 (Ctrl+C to stop)
#   lane        live camera lane result: valid, lateral offset, heading, lane width (Ctrl+C to stop)
#   camera      save one camera frame + the lane overlay to ~/demo_camera.jpg and ~/demo_overlay.jpg
#   esp         stop ROS, ask the ESP32 for its own status line 5 times (IMU, gyro, encoder ticks, range, fault)
#   start1 / start2   start the ROS stack for Task 1 / Task 2 (no driving)
#   stop        disable the motors at once
cd ~/Downloads/AMR_Integrated_System
source /opt/ros/jazzy/setup.bash; source ros2_ws/install/setup.bash
PORT=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0

case "$1" in
  status)
    echo "== ROS nodes"; ros2 node list
    echo "== driver"; timeout 5 ros2 topic echo --once /driver/status 2>/dev/null | head -3
    echo "== controller"; timeout 5 ros2 topic echo --once /control/status 2>/dev/null | head -3 ;;
  topics)
    ros2 topic list
    for t in /camera/image_raw /vision/lane /robot/state /control/cmd_vel; do
      echo "== rate of $t"; timeout 6 ros2 topic hz $t 2>/dev/null | grep -m1 "average rate"; done ;;
  robot)      ros2 topic echo /robot/state ;;
  ultrasonic) ros2 topic echo /sensors/front_range --field range ;;
  lane)       ros2 topic echo /vision/lane ;;
  camera)
    python3 - <<'EOF'
import time, rclpy, cv2
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
rclpy.init(); n = rclpy.create_node('demo_camera'); br = CvBridge(); got = {}
for topic, name in (('/camera/image_raw', 'camera'), ('/vision/overlay', 'overlay')):
    n.create_subscription(Image, topic, lambda m, k=name: got.__setitem__(k, br.imgmsg_to_cv2(m, 'bgr8')), qos_profile_sensor_data)
t = time.time()
while len(got) < 2 and time.time()-t < 10: rclpy.spin_once(n, timeout_sec=0.1)
import os
for k, img in got.items():
    p = os.path.expanduser(f'~/demo_{k}.jpg'); cv2.imwrite(p, img); print('saved', p)
if not got: print('no image: is the stack running? (bash demo.sh start1)')
EOF
    ;;
  esp)
    echo "stopping ROS so the serial port is free (the stack is restarted with start1/start2 afterwards)"
    pids=$(ps -eo pid,args | awk '/ros2 launch amr_system|install\/amr_(system|vision)\/lib/ && !/awk/ {print $1}')
    [ -n "$pids" ] && kill -TERM $pids; sleep 4
    python3 - "$PORT" <<'EOF'
import sys, time, serial
s = serial.Serial(sys.argv[1], 460800, timeout=0.3); s.dtr = False; s.rts = False
time.sleep(3.0)  # opening the port can reset the ESP32: it needs ~2.5 s (gyro calibration, keep the car still)
for i in range(5):
    s.reset_input_buffer(); s.write(b'?\n'); time.sleep(0.4)
    txt = s.read(2000).decode(errors='replace')
    line = next((l for l in txt.split('\n') if l.startswith('#')), '(no status line)')
    print(line.strip()); time.sleep(0.6)
s.close()
EOF
    echo "now run: bash demo.sh start1   (or start2)" ;;
  start1) bash restart_amr.sh 1; sleep 25; ros2 node list ;;
  start2) bash restart_amr.sh 2; sleep 25; ros2 node list ;;
  stop)
    python3 - <<'EOF'
import time, rclpy
from std_msgs.msg import Bool
rclpy.init(); n = rclpy.create_node('demo_stop'); p = n.create_publisher(Bool, '/system/enable', 10)
t = time.time()
while time.time()-t < 2: p.publish(Bool(data=False)); rclpy.spin_once(n, timeout_sec=0.05)
print('motors disabled')
EOF
    ;;
  *) sed -n '2,13p' "$0" ;;
esac
