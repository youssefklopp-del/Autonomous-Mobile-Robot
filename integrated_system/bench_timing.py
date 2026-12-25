"""Passive bench timing monitor. No camera, serial or command publishers."""
from collections import Counter
import json,time
def summarize(frames,ticks):
    print("Lane messages:",len(frames),"valid:",sum(r[2] for r in frames))
    if not frames:return
    print("Reasons:",dict(Counter(r[3] for r in frames)))
    print("Metric valid:",sum(r[4] for r in frames))
    def stats(label,values):
        if values:
            a=sorted(values)
            print(label,"ms median/p95/max:",*[round(a[round(q*(len(a)-1))]*1000,1) for q in (.5,.95,1)])
    stats("Age on receipt",[r[1] for r in frames])
    stats("Message gap",[b[0]-a[0] for a,b in zip(frames,frames[1:])])
    stats("Age sampled at 20 Hz",[x for x in ticks])
    print("Age >350ms:",sum(x>.35 for x in ticks),"/",len(ticks),"negative:",sum(x<0 for x in ticks))
def main():
    import rclpy
    from std_msgs.msg import String
    from amr_vision_msgs.msg import LaneEstimate
    rclpy.init()
    node=rclpy.create_node("passive_lane_timing")
    frames=[];ticks=[];states=Counter()
    def lane(m):
        age=(node.get_clock().now().nanoseconds-m.header.stamp.sec*10**9-m.header.stamp.nanosec)*1e-9
        frames.append((time.monotonic(),age,m.valid,m.reason,m.metric_valid))
    def tick():
        if frames:ticks.append(frames[-1][1]+(time.monotonic()-frames[-1][0]))
    def status(m):
        d=json.loads(m.data)
        states[(d.get('mode'),d.get('state'),d.get('reason'))]+=1
    node.create_subscription(LaneEstimate,'/vision/lane',lane,10)
    node.create_subscription(String,'/control/status',status,10)
    node.create_timer(.05,tick)
    print("Observing for 60 seconds...",flush=True)
    end=time.monotonic()+60
    try:
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    summarize(frames,ticks)
    print("Controller:",dict(states))
if __name__=='__main__':main()
