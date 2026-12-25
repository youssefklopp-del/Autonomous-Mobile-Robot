"""Read-only offline diagnostic. Run from the AMR project root."""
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
img=cv.imread("before.png")
if img is None or img.shape[:2]!=(480,640):sys.exit("Need raw 640x480 before.png")
pix=np.float64([[20.4,208.5],[593.7,185],[143.1,144.4],[464.2,131.3]])
world=np.float64([[.70,.24],[.70,-.24],[1.05,.24],[1.05,-.24]])
H=cv.findHomography(pix,world,0)[0]
check=transform(H,np.float64([[118.8,173.5],[483.5,159.8]]))
err=np.linalg.norm(check-[[.85,.20],[.85,-.20]],axis=1)
print("Offline only. Holdout errors mm:",np.round(err*1000,2),"limit 15 mm. Control disabled.")
s=Settings(roi_top=.31,roi_bottom=.382,threshold=130,lookahead_m=.85,intrinsics_file=str(p))
pipe=Pipeline(s)
b,_,ys,_,_=segment(pipe.preprocess(img),s)
print("Boundaries:",len(b))
if len(b)!=2:sys.exit("Need exactly two lines")
fits=[]
for fit,*_ in b:
    pts=np.column_stack([np.polyval(fit,ys),ys])
    if any(cv.pointPolygonTest(cv.convexHull(pix.astype('float32')),tuple(map(float,q)),False)<0 for q in pts):sys.exit("Outside calibration area")
    x,y=transform(H,pts).T
    if not min(x)<=.85<=max(x):sys.exit("Lookahead outside sample")
    fits.append(np.polyfit(x,y,1))
l,r=np.polyval(fits[0],.85),np.polyval(fits[1],.85)
print("Estimated width at 85 cm (mm):",round((l-r)*1000,1))
print("Estimated center offset (mm):",round((l+r)*500,1))
print("No config changes. No ROS or motor commands.")

