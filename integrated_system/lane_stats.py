import collections, time, rclpy
from amr_vision_msgs.msg import LaneEstimate
rclpy.init(); n = rclpy.create_node('lane_stats'); rows = []
n.create_subscription(LaneEstimate, '/vision/lane', lambda m: rows.append(m), 10)
end = time.time() + 10
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
print('frames', len(rows))
print('reason', collections.Counter(m.reason for m in rows))
print('metric', collections.Counter(m.metric_reason for m in rows))
print('lines', collections.Counter(m.boundary_count for m in rows))
ok = [m for m in rows if m.valid]
if ok:
    c = sorted(m.confidence for m in ok); a = sorted(m.source_age_s for m in ok)
    print('confidence min/median/max', round(c[0], 2), round(c[len(c)//2], 2), round(c[-1], 2), '| below 0.65:', sum(x < 0.65 for x in c))
    print('age max s', round(a[-1], 3), '| lookahead', ok[0].lookahead_m, '| width median', round(sorted(m.lane_width_m for m in ok)[len(ok)//2], 3))
print('sequence', ''.join('1' if (m.valid and m.control_ready) else '0' for m in rows))
