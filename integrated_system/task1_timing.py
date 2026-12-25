"""Read-only ROS diagnostic. Run from the AMR project root."""
import sys,json
from pathlib import Path
import numpy as np
import cv2 as cv
sys.path.insert(0,str(Path("ros2_ws/src/amr_vision").resolve()))
from amr_vision.core import Settings, Pipeline, segment
from amr_vision.geometry import transform
p=Path("calibration/webcam_k3_trial.json")
d=json.loads(p.read_text())
if not (np.allclose(d["camera_matrix"],[[625.052302,0,308.730239],[0,625.599660,209.914382],[0,0,1]],atol=1e-5) and np.allclose(d["distortion_coefficients"],[-.3319156,-.11678429,.0146355,.00227578,0],atol=1e-6)):
    sys.exit("Different intrinsics. Re-measure markers.")
pix=np.float64([[20.4,208.5],[593.7,185],[143.1,144.4],[464.2,131.3]])
world=np.float64([[.70,.24],[.70,-.24],[1.05,.24],[1.05,-.24]])
H=cv.findHomography(pix,world,0)[0]
check=transform(H,np.float64([[118.8,173.5],[483.5,159.8]]))
err=np.linalg.norm(check-[[.85,.20],[.85,-.20]],axis=1)
print("Experimental only. Holdout errors mm:",np.round(err*1000,2),"limit 15 mm. No control output.")
s=Settings(roi_top=.31,roi_bottom=.382,threshold=130,lookahead_m=.85,intrinsics_file=str(p))
pipe=Pipeline(s)
def measure(img):
    if img.shape[:2]!=(480,640): raise ValueError("resolution mismatch")
    b,_,ys,_,_=segment(pipe.preprocess(img),s)

    if len(b)!=2:raise ValueError("Need exactly two lines")
    fits=[]
    for fit,*_ in b:
        pts=np.column_stack([np.polyval(fit,ys),ys])
        if any(cv.pointPolygonTest(cv.convexHull(pix.astype('float32')),tuple(map(float,q)),False)<0 for q in pts):raise ValueError("Outside calibration area")
        x,y=transform(H,pts).T
        if not min(x)<=.85<=max(x):raise ValueError("Lookahead outside sample")
        fits.append(np.polyfit(x,y,1))
    l,r=np.polyval(fits[0],.85),np.polyval(fits[1],.85)
    return (l-r)*1000,(l+r)*500,np.arctan((fits[0][0]+fits[1][0])/2)

def main():
    import rclpy,time
    from collections import Counter
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init()
    node=rclpy.create_node('ground_measurement_observer')
    bridge=CvBridge()
    counts=Counter()
    data=[]; timing=[]
    def read(msg):
        counts['received']+=1
        begin=time.monotonic()
        stamp=msg.header.stamp
        src=stamp.sec+stamp.nanosec*1e-9
        try:
            row=measure(bridge.imgmsg_to_cv2(msg,'bgr8'))
            if not np.isfinite(row).all(): raise ValueError('nonfinite')
            
        except Exception as e:
            counts[str(e)[:90]]+=1
            row=None
        now=time.monotonic()
        timing.append((src,begin-start,now-begin))
        data.append((now-start, node.get_clock().now().nanoseconds*1e-9-src,row))
    qos_profile_sensor_data.depth=1
    node.create_subscription(Image,'/camera/image_raw',read,qos_profile_sensor_data)
    print('Reading raw images for 30 seconds. Diagnostic only.',flush=True)
    start=time.monotonic();end=start+30
    try:
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(dict(counts),'recorded:',len(data))
    if not data:sys.exit('No usable frames. Check /camera/image_raw and resolution.')
    stats(timing,data)
    report(data)

def stats(timing,data):
    print("First result ms",round(data[0][0]*1000,1))
    col=np.array(timing).T
    for label,a in [('source stamp gap',np.diff(col[0])),('callback gap',np.diff(col[1])),('processing',col[2]),('age at result',[r[1] for r in data])]:
        if len(a):print(label,'ms median/p95/max',np.round(np.percentile(a,[50,95,100])*1000,1))

sys.path.insert(0,str(Path('ros2_ws/src/amr_system').resolve()))
from amr_system.control import Config,Controller,Sensors
from amr_system.mock import MockTransport
from amr_system.driver import Driver
from amr_system.odometry import Geometry,Estimator

from amr_system.odometry import wheels
def report(data):
    valid=[r for _,_,r in data if r is not None]
    if not valid:sys.exit('No usable lane measurements')
    print('Valid',len(valid),'max gap ms',round(max(np.diff([t for t,_,_ in data]),default=0)*1000,1))
    width,lat,h=np.median(valid,axis=0)
    offset=-(lat/1000-.85*np.tan(h))*np.cos(h)
    print('Sim start y mm, yaw deg:',round(offset*1000,2),round(-np.degrees(h),3))
    idx=0
    look=.85
    cfg=Config(task=1,physical=False,task_length=2.,speed=.1,robot_length=.28,base_to_front=.21,base_to_rear=.07,robot_width=.24,lane_width=.386,lookahead=.85,obstacle_sensor='ir',ir_min_detection_m=.3,front_sensor_x=.21)
    g=Geometry(wheel_radius_m=.0425,track_width_m=.2,ticks_per_revolution=1553)
    peer=MockTransport(g,1,'ir',.3)
    peer.y=offset;peer.yaw=-h
    ctrl=Controller(cfg)
    driver=Driver(peer)
    od=Estimator(g)
    first=None
    for step in range(1,3001):
        t=step*.01
        if step%2==0:
            peer.advance(t)
            for f in driver.tick(t):
                od.update(f['sample_ms']/1000,f['left_ticks'],f['right_ticks'],f['gyro_z_radps'])
                ctrl.set_sensors(Sensors(t,od.x,od.y,od.yaw,f['gyro_z_radps'],float('nan'),False,f['estop'],driver.fault or f['fault'],driver.ready(t),f['imu_valid'],f['sensor_kind'],f['obstacle_detected'],f['obstacle_valid']))
        if step==40:
            if not driver.arm(True,t): raise RuntimeError("Mock link unavailable")
            ctrl.enable(True,t)
        while idx<len(data) and data[idx][0]<=t:
            arrival,age,row=data[idx]
            idx+=1
            l=peer.lane(arrival,ctrl.expected_target(),0,look)
            l.source_age=age
            if row is None:
                l.valid=l.metric_valid=False
            else:
                l.width=row[0]/1000
                l.lateral+=(row[1]-lat)/1000
                l.heading+=row[2]-h
            l.x,l.y,l.yaw=od.x,od.y,od.yaw
            ctrl.set_lane(l)
        if step%5: continue
        cmd=ctrl.tick(t)
        driver.set_command(cmd.v,cmd.w,t)
        if cmd.state=='FOLLOW' and first is None:
            first=cmd.w
            print('First virtual L/R rad/s:',np.round(wheels(cmd.v,cmd.w,g),4))
        if cmd.state in ('FAULT','COMPLETE'):break
    if cmd.state=='FAULT' and idx:
        arrival,age,row=data[idx-1]
        wait=t-arrival
        print("FAULT frame",idx,"valid geometry",row is not None,"lane_ok",ctrl.lane_ok(ctrl.lane))
        print("ms: source age",round(age*1000,2),"wait",round(wait*1000,2),"total",round((wait+max(0,age))*1000,2),"limit",cfg.observation_timeout*1000)
        print("next result gap ms",round((data[idx][0]-arrival)*1000,1) if idx<len(data) else None)
    driver.close(t)
    print("Simulation:",cmd.state,cmd.reason,"t",round(t,2),"x m",round(peer.x,4),"y mm",round(peer.y*1000,2),"final v,w",cmd.v,cmd.w)

if __name__=='__main__':main()
