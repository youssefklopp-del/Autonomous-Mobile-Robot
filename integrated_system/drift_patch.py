#!/usr/bin/env python3
"""Fix odometry drift that faulted Task 1 (outer_road_footprint_margin_exceeded while the camera saw the robot centred).
1. odometry.py: while both encoders are still the robot cannot rotate -> yaw is held and the gyro bias is re-estimated.
2. control.py: in FOLLOW every new good camera frame pulls the odom road reference (direction + lateral) toward the
   camera measurement, so gyro drift cannot accumulate over 10 m.
3. hardware configs: measured stationary gyro bias -0.01085 rad/s (398 samples, sd 0.001, 2026-12-23)."""
import json, shutil
from pathlib import Path
def patch(path, tag, edits):
    p = Path(path); s = p.read_text()
    if tag in s: print('already patched:', path); return
    shutil.copy(p, str(p) + '.before_drift')
    for old, new in edits:
        assert s.count(old) == 1, f'{path}: expected text not found once: {old[:60]!r}'
        s = s.replace(old, new)
    p.write_text(s); print('patched:', path)
O = 'ros2_ws/src/amr_system/amr_system/'
patch(O + 'odometry.py', 'auto_bias', [
    ("        self.x = self.y = self.yaw = self.v = self.w = 0.0\n",
     "        self.x = self.y = self.yaw = self.v = self.w = 0.0\n"
     "        self.auto_bias = 0.0  # extra gyro bias learned while the wheels are still\n"),
    ("        angle = self.g.gyro_weight*(gyro-self.g.gyro_bias_radps)*dt+(1-self.g.gyro_weight)*wheel_delta\n",
     "        if left_ticks == l0 and right_ticks == r0:\n"
     "            # auto_bias: a wheeled robot with both encoders still is not rotating; learn the residual bias\n"
     "            self.auto_bias += 0.02*(gyro-self.g.gyro_bias_radps-self.auto_bias)\n"
     "            angle = 0.0\n"
     "        else:\n"
     "            angle = (self.g.gyro_weight*(gyro-self.g.gyro_bias_radps-self.auto_bias)*dt\n"
     "                     +(1-self.g.gyro_weight)*wheel_delta)\n"),
])
patch(O + 'nodes.py', 'auto_bias', [
    ("        s.gyro_z_radps = float(f['gyro_z_radps'])-e.g.gyro_bias_radps\n",
     "        s.gyro_z_radps = float(f['gyro_z_radps'])-e.g.gyro_bias_radps-e.auto_bias  # auto_bias\n"),
])
patch(O + 'control.py', 'camera_anchor', [
    ("        self.previous_sensor = None\n\n    def enable(",
     "        self.previous_sensor = None\n        self.anchor_time = -math.inf\n\n    def enable("),
    ("        if self.state not in ('CHANGE', 'FINISH') and not lane_fresh:\n",
     "        if self.state == 'FOLLOW' and lane_fresh and self.lane.time > self.anchor_time:\n"
     "            self.camera_anchor(self.lane)\n"
     "            x, y, heading = self.road_pose()\n"
     "        if self.state not in ('CHANGE', 'FINISH') and not lane_fresh:\n"),
    ("    def predicted_center(self):\n",
     "    def camera_anchor(self, l, a=0.15):\n"
     "        \"\"\"camera_anchor: blend the odom road line toward the camera-measured one (keeps along-track x).\"\"\"\n"
     "        self.anchor_time = l.time\n"
     "        x0, y0, theta = self.road\n"
     "        theta_m = wrap(l.yaw+l.heading)\n"
     "        base_y = l.lateral-l.lookahead*math.tan(l.heading)\n"
     "        px, py = l.x-math.sin(theta_m)*base_y, l.y+math.cos(theta_m)*base_y   # measured lane-centre point\n"
     "        xp = math.cos(theta)*(px-x0)+math.sin(theta)*(py-y0)\n"
     "        yp = -math.sin(theta)*(px-x0)+math.cos(theta)*(py-y0)\n"
     "        tn = wrap(theta+a*wrap(theta_m-theta))\n"
     "        yn = yp+a*(self.target_index*self.c.lane_width-yp)\n"
     "        self.road = (px-xp*math.cos(tn)+yn*math.sin(tn), py-xp*math.sin(tn)-yn*math.cos(tn), tn)\n\n"
     "    def predicted_center(self):\n"),
])
I = Path('integration')
for n in ('system.hardware.task1.json', 'system.hardware.task2.json'):
    d = json.loads((I / n).read_text())
    if d['geometry'].get('gyro_bias_radps') != -0.01085:
        shutil.copy(I / n, I / (n + '.before_drift')); d['geometry']['gyro_bias_radps'] = -0.01085
        (I / n).write_text(json.dumps(d, indent=2)); print('bias set:', n)
