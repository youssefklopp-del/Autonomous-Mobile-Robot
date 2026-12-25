#!/usr/bin/env python3
"""Record raw camera frames + odometry + range to runs/<name>/ (read-only, does not drive). Usage: rec_frames.py <name> <seconds>"""
import sys, os, time, json, cv2 as cv, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Range
from cv_bridge import CvBridge
from amr_robot_msgs.msg import RobotState
name, secs = sys.argv[1], float(sys.argv[2]); out = f'runs/{name}'; os.makedirs(out, exist_ok=True)
rclpy.init(); n = rclpy.create_node('rec_frames'); br = CvBridge(); S = {'state': None, 'rng': None}; log = open(f'{out}/log.jsonl', 'w'); k = [0]
def on_img(m):
    st = S['state']; f = br.imgmsg_to_cv2(m, 'bgr8'); fn = f'{k[0]:04d}.jpg'; cv.imwrite(f'{out}/{fn}', f, [cv.IMWRITE_JPEG_QUALITY, 92])
    log.write(json.dumps(dict(f=fn, t=time.time(), x=st.x_m if st else None, y=st.y_m if st else None, yaw=st.yaw_rad if st else None, rng=S['rng'])) + '\n'); k[0] += 1
n.create_subscription(Image, '/camera/image_raw', on_img, qos_profile_sensor_data)
n.create_subscription(RobotState, '/robot/state', lambda m: S.update(state=m), 10)
n.create_subscription(Range, '/sensors/front_range', lambda m: S.update(rng=m.range), qos_profile_sensor_data)
t0 = time.time(); last = 0
while time.time() - t0 < secs:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() - last > 5: last = time.time(); st = S['state']; print(f'{time.time()-t0:5.0f}s frames {k[0]} x={st.x_m if st else 0:.2f}', flush=True)
log.close(); print('saved', k[0], 'frames to', out)
