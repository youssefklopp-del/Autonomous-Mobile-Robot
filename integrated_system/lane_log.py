import sys, time, rclpy
from amr_vision_msgs.msg import LaneEstimate
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('lane_log'); t0 = time.time(); last = [None, None]
def lane(m):
    k = (m.reason, m.metric_reason)
    if k != last[0]:
        print(f'{time.time()-t0:6.2f}s lane  {m.reason:24s} {m.metric_reason:30s} lines={m.boundary_count} lat={m.lateral_error_m:.3f}', flush=True); last[0] = k
def ctrl(m):
    s = m.data[:90]
    if s != last[1]: print(f'{time.time()-t0:6.2f}s ctrl  {s}', flush=True); last[1] = s
n.create_subscription(LaneEstimate, '/vision/lane', lane, 10)
n.create_subscription(String, '/control/status', ctrl, 10)
end = t0 + float(sys.argv[1] if len(sys.argv) > 1 else 30)
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
