"""Run from project root. ros: subscribe only. usb: disabled zero probe only."""
import sys, json, time, collections
from pathlib import Path
C=collections.Counter

def ros():
    import rclpy
    from std_msgs.msg import String
    from amr_robot_msgs.msg import RobotState
    from geometry_msgs.msg import TwistStamped
    rclpy.init()
    n=rclpy.create_node("amr_passive_check")
    counts=C()
    ages={"state":[],"cmd":[],"feedback":[]}
    prev={}
    bad=[]
    def sample(k,m):
        s=m.header.stamp
        stamp=s.sec*10**9+s.nanosec
        age=(n.get_clock().now().nanoseconds-stamp)/1e6
        ages[k].append(age)
        if age<0 or age>(250 if k=="state" else 200): counts[k+"_age_invalid"]+=1
        if stamp<=prev.get(k,-1): counts[k+"_non_increasing"]+=1
        prev[k]=stamp
        if k=="state":
            counts["state "+m.header.frame_id+" physical="+str(m.physical)]+=1
        else:
            counts["cmd "+m.header.frame_id]+=1
    def status(m):
        d=json.loads(m.data)
        bad.append(d["bad_frames"])
        counts["driver_fault="+str(d["fault"])]+=1
        if d["feedback_age_s"] is not None: ages["feedback"].append(d["feedback_age_s"]*1000)
    n.create_subscription(RobotState,"/robot/state",lambda m:sample("state",m),10)
    n.create_subscription(TwistStamped,"/control/cmd_vel",lambda m:sample("cmd",m),1)
    n.create_subscription(String,"/driver/status",status,10)
    try:
        end=time.monotonic()+20
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
        for topic in ("/robot/state","/driver/status","/control/cmd_vel"):
            print(topic,[p.node_name for p in n.get_publishers_info_by_topic(topic)])
        for k,a in ages.items():
            print(k,len(a),"age ms min/max", (round(min(a),2),round(max(a),2)) if a else "no samples")
        print("bad_frames first/last",bad[:1],bad[-1:])
        print(dict(counts))
    finally:
        n.destroy_node()
        rclpy.shutdown()

def usb():
    sys.path.insert(0,str(Path("ros2_ws/src/amr_system").resolve()))
    from amr_system.driver import Driver,SerialTransport
    from amr_system.protocol import decode,feedback,Framer
    cfg=json.loads(Path("integration/system.hardware.task1.json").read_text())["driver"]
    errors=C()
    parser=Framer()
    class Probe(SerialTransport):
        def read(self):
            data=super().read()
            for raw in parser.feed(data):
                try: feedback(decode(raw))
                except ValueError as e:
                    errors[("startup " if time.monotonic()-start<3 else "later ")+str(e)[:80]]+=1
            return data
        def write(self,data):
            c=decode(data)
            if c["type"]!="cmd" or c["enable"] is not False or c["v_mps"]!=0 or c["w_radps"]!=0:
                raise ValueError("Blocked unexpected command")
            return super().write(data)
    start=time.monotonic()
    d=Driver(Probe(cfg["port"],cfg["baudrate"]),physical=True,verified=False,now=start)
    count=0
    try:
        while time.monotonic()-start<30:
            count+=len(d.tick(time.monotonic()))
            if d.fault: break
            time.sleep(.02)
    finally:
        d.close(time.monotonic())
    print("samples",count,"bad_frames",d.bad_frames,"fault",repr(d.fault),"rejections",dict(errors))

if __name__=="__main__":
    if sys.argv[1:]==["ros"]: ros()
    elif sys.argv[1:]==["usb"]: usb()
    else: sys.exit("Choose ros or usb")
