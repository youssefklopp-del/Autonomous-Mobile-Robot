#!/usr/bin/env python3
"""One Task 1 try with a log: enables once the ESP link has been healthy for 3 s (and >= 5 s after start), sends disable at the end, and prints
controller/vision changes plus the worst message gaps each second (CPU stalls show up here).
Run in window 2 while run_on_pi.sh runs in window 1:  python3 run_log.py [seconds]"""
import sys, time, collections, rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from amr_vision_msgs.msg import LaneEstimate
from amr_robot_msgs.msg import RobotState

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 35.0
rclpy.init(); n = rclpy.create_node('run_log'); t0 = time.monotonic()
enable = n.create_publisher(Bool, '/system/enable', 10)
last = {'lane': None, 'ctrl': None}; seen = {}; worst = {}; ok_since = [None]; recent = collections.deque(maxlen=6)

def t(): return time.monotonic() - t0
def gap(name):  # largest time between two messages of a topic, per 1 s window
    now = time.monotonic()
    if name in seen: worst[name] = max(worst.get(name, 0.0), now - seen[name])
    seen[name] = now

def on_lane(m):
    gap('lane'); k = (m.reason, m.metric_reason)
    age = n.get_clock().now().nanoseconds / 1e9 - (m.header.stamp.sec + m.header.stamp.nanosec / 1e9)
    row = (f'{t():6.2f}s   conf={m.confidence:.2f} width={m.lane_width_m:.3f} look={m.lookahead_m:.2f} age={age:.2f} '
           f'lat={m.lateral_error_m:.3f} head={m.heading_error_rad:.3f} valid={m.valid} metric={m.metric_valid} ready={m.control_ready}')
    recent.append(row)
    if m.valid and (m.confidence < 0.65 or abs(m.lane_width_m - 0.40) > 0.06 or age > 0.3): print(row + '  <-- weak', flush=True)
    if k != last['lane']:
        print(f'{t():6.2f}s lane  {m.reason} / {m.metric_reason}  lines={m.boundary_count} lat={m.lateral_error_m:.3f}', flush=True)
        last['lane'] = k
def on_ctrl(m):
    s = m.data[:110]
    if s != last['ctrl']:
        print(f'{t():6.2f}s ctrl  {s}', flush=True); last['ctrl'] = s
        if '"FAULT"' in s: print('   last lane frames before the fault:\n' + '\n'.join(recent), flush=True)
def on_state(m):
    gap('state')
    healthy = m.link_ready and m.imu_valid and not m.fault
    ok_since[0] = (ok_since[0] or time.monotonic()) if healthy else None
    if not healthy and last.get('state') != m.fault:
        last['state'] = m.fault
        print(f'{t():6.2f}s state link={m.link_ready} imu={m.imu_valid} fault={m.fault!r}', flush=True)

n.create_subscription(LaneEstimate, '/vision/lane', on_lane, 10)
n.create_subscription(String, '/control/status', on_ctrl, 10)
n.create_subscription(RobotState, '/robot/state', on_state, qos_profile_sensor_data)
enabled = False; next_report = 1.0
try:
    while t() < DURATION:
        rclpy.spin_once(n, timeout_sec=0.02)
        if not enabled and t() >= 5.0 and ok_since[0] and time.monotonic() - ok_since[0] >= 3.0:
            enable.publish(Bool(data=True)); enabled = True; print(f'{t():6.2f}s >>> ENABLE sent', flush=True)
        if t() >= next_report:
            msg = ' '.join(f'{k}={v*1000:.0f}ms' for k, v in sorted(worst.items()))
            if any(v > 0.2 for v in worst.values()): print(f'{t():6.2f}s worst gap {msg}  <-- slow', flush=True)
            if not enabled and int(t()) % 5 == 0: print(f'{t():6.2f}s waiting: ESP link not healthy for 3 s yet', flush=True)
            worst.clear(); next_report += 1.0
finally:
    enable.publish(Bool(data=False)); time.sleep(0.2); print(f'{t():6.2f}s >>> DISABLE sent (end of log)', flush=True)
