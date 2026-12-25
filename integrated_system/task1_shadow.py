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
    data=[]
    def read(msg):
        counts['received']+=1
        try:
            row=measure(bridge.imgmsg_to_cv2(msg,'bgr8'))
            if not np.isfinite(row).all(): raise ValueError('nonfinite')
            data.append(row)
        except Exception as e:
            counts[str(e)[:90]]+=1
    qos_profile_sensor_data.depth=1
    node.create_subscription(Image,'/camera/image_raw',read,qos_profile_sensor_data)
    print('Reading raw images for 30 seconds. Diagnostic only.',flush=True)
    end=time.monotonic()+30
    try:
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(dict(counts),'measured:',len(data))
    if not data:sys.exit('No usable frames. Check /camera/image_raw and resolution.')
    report(data)

def report(data):
    w,y,h=np.array(data).T
    base=y/1000-.85*np.tan(h)
    print("Width mean/std mm",round(w.mean(),2),round(w.std(),2),"difference from 386 mm",round(w.mean()-386,2))
    print("Lookahead offset mm",round(y.mean(),2),"heading deg",round(np.degrees(h.mean()),3),"estimated axle offset mm",round(1000*base.mean(),2))
    print("Stationary gyro assumed zero. Formula only; not a controller output.")
    vals=[]
    for name,dy in [("center",0),("robot_left",.03),("robot_right",-.03)]:
        omega=2*(base-dy)+1.8*h
        vals.append(omega.mean())
        print(name,"mean/std rad/s",round(omega.mean(),4),round(omega.std(),4),"outside margin",int((np.abs(base-dy)>.058).sum()))
    print("Opposite signs for virtual offsets:",vals[1]<0<vals[2])

if __name__=="__main__":main()
