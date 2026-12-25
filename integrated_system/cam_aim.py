#!/usr/bin/env python3
"""Live helper for putting the camera back where it was calibrated (robot centred and parallel in the lane).
Twice a second it finds the two tape lines on 3 image rows and compares them with where the calibration
expects them, then says which way to move the camera. Aim for 'OK' on all rows, then tighten the mount."""
import sys, time, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
sys.path.insert(0, 'ros2_ws/src/amr_vision')
from amr_vision.core import Pipeline, Settings
import cv2 as cv

TARGET = {127: (209, 442), 143: (186, 475), 159: (163, 509)}   # from calibration/ground.json, lines at y=+-0.20 m
TOL = 12                                                        # px
p = Pipeline(Settings.from_file('integration/vision.hardware.task1.json')); br = CvBridge()
rclpy.init(); n = rclpy.create_node('cam_aim'); last = [0.0]

def runs(row):
    dark = np.flatnonzero(row < p.settings.threshold); out = []
    if dark.size:
        for seg in np.split(dark, np.flatnonzero(np.diff(dark) > 1) + 1):
            if 2 <= seg.size <= 64: out.append(int(seg.mean()))
    return out

def on_image(msg):
    if time.monotonic() - last[0] < 0.5: return
    last[0] = time.monotonic()
    g = cv.cvtColor(p.preprocess(br.imgmsg_to_cv2(msg, 'bgr8')), cv.COLOR_BGR2GRAY)
    parts, hints = [], set()
    for v, (tl, tr) in TARGET.items():
        c = runs(g[v])
        if len(c) != 2:
            parts.append(f'row{v}: {len(c)} lines'); hints.add('tilt DOWN' if len(c) < 2 else 'clear the floor / something dark'); continue
        (l, r) = c; dw = (r - l) - (tr - tl); dm = (l + r) / 2 - (tl + tr) / 2
        ok = abs(l - tl) <= TOL and abs(r - tr) <= TOL
        parts.append(f'row{v}: L{l}/{tl} R{r}/{tr}' + (' OK' if ok else ''))
        if dw < -TOL: hints.add('tilt DOWN')
        elif dw > TOL: hints.add('tilt UP')
        if dm > TOL: hints.add('turn camera RIGHT')
        elif dm < -TOL: hints.add('turn camera LEFT')
    print(('ALL GOOD  ' if not hints else '') + ' | '.join(parts) + ('  -> ' + ', '.join(sorted(hints)) if hints else ''), flush=True)

n.create_subscription(Image, '/camera/image_raw', on_image, qos_profile_sensor_data)
try: rclpy.spin(n)
except KeyboardInterrupt: pass
