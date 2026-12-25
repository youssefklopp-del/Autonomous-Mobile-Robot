#!/usr/bin/env python3
"""Task 1 test recorder: enables the robot, logs every controller state/reason change with lane + odom,
auto-disables on FAULT / COMPLETE / timeout / Ctrl+C.  Usage: python3 t1_record.py [seconds] [--no-enable]"""
import json, sys, time, rclpy
from std_msgs.msg import String, Bool
from amr_vision_msgs.msg import LaneEstimate
from amr_robot_msgs.msg import RobotState
LIMIT = float(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1][0].isdigit() else 90.0
rclpy.init(); n = rclpy.create_node('t1_record'); en = n.create_publisher(Bool, '/system/enable', 10)
L = {}; S = {}; last = [None]; t0 = time.monotonic(); bad = [0, 0]; done = [False]
def lane(m):
    L.update(ok=m.control_ready, why=m.reason + '/' + m.metric_reason, w=m.lane_width_m, lat=m.lateral_error_m,
             hd=m.heading_error_rad, ms=m.processing_ms); bad[0] += 1; bad[1] += (not m.control_ready)
def state(m): S.update(x=m.x_m, y=m.y_m, yaw=m.yaw_rad, v=m.v_mps, rng=m.front_m, armed=m.driver_armed, fault=m.fault)
def status(m):
    d = json.loads(m.data); key = (d['state'], d['reason'])
    if key != last[0]:
        last[0] = key
        print(f"{time.monotonic()-t0:6.2f}s {d['state']:9} {d['reason']:40} v={d['v_mps']:.2f} w={d['w_radps']:+.2f} | "
              f"lane {L.get('ok')} {L.get('why')} w={L.get('w',0):.3f} lat={L.get('lat',0):+.3f} hd={L.get('hd',0):+.3f} "
              f"{L.get('ms',0):.0f}ms | x={S.get('x',0):.2f} y={S.get('y',0):+.3f} rng={S.get('rng',0):.2f} armed={S.get('armed')} {S.get('fault','')}",
              flush=True)
    if d['state'] in ('FAULT', 'COMPLETE') and S.get('armed'): done[0] = True
n.create_subscription(LaneEstimate, '/vision/lane', lane, 10)
n.create_subscription(RobotState, '/robot/state', state, 10)
n.create_subscription(String, '/control/status', status, 10)
def send(v):
    for _ in range(3): en.publish(Bool(data=v)); rclpy.spin_once(n, timeout_sec=0.05)
try:
    while en.get_subscription_count() < 2 and time.monotonic() - t0 < 15: rclpy.spin_once(n, timeout_sec=0.05)
    print('enable subscribers:', en.get_subscription_count(), flush=True)
    for _ in range(20): rclpy.spin_once(n, timeout_sec=0.05)
    if '--no-enable' not in sys.argv:
        for attempt in range(3):
            send(True); t1 = time.monotonic()
            while time.monotonic() - t1 < 1.5 and not S.get('armed'): rclpy.spin_once(n, timeout_sec=0.05)
            if S.get('armed'): break
        done[0] = False  # ignore any FAULT seen before the enable
        print('ENABLED, driver armed =', S.get('armed'), flush=True)
        if not S.get('armed'): done[0] = True
    while time.monotonic() - t0 < LIMIT and not done[0]: rclpy.spin_once(n, timeout_sec=0.05)
    for _ in range(10): rclpy.spin_once(n, timeout_sec=0.05)
finally:
    send(False); print(f'DISABLED. lane msgs {bad[0]}, not ready {bad[1]}. final x={S.get("x",0):.2f} m', flush=True)
    n.destroy_node(); rclpy.shutdown()
