"""Measured planar geometry; bench coordinates are distinct from robot frames."""
import hashlib
import json
from pathlib import Path
import cv2 as cv
import numpy as np


def load_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def identifier(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,allow_nan=False).encode()).hexdigest()[:16]


def points(value, name, minimum):
    a=np.asarray(value,dtype=np.float64)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<minimum or not np.isfinite(a).all():
        raise ValueError(f"{name}: need at least {minimum} finite [x,y] points")
    if len(np.unique(a,axis=0))!=len(a):
        raise ValueError(f"{name}: duplicate points")
    return a


def transform(h,p):
    a=np.asarray(p,dtype=np.float64)
    hom=np.column_stack([a,np.ones(len(a))])@np.asarray(h,dtype=np.float64).T
    if np.any(np.abs(hom[:,2])<1e-8):
        raise ValueError("Points approach the homography horizon")
    out=hom[:,:2]/hom[:,2,None]
    if not np.isfinite(out).all():
        raise ValueError("Non-finite projection")
    return out


def inside(hull,p):
    return all(cv.pointPolygonTest(hull,(float(x),float(y)),False)>=0 for x,y in p)


def build_mapping(spec):
    """Fit correspondence data and check independent measured holdout points."""
    image=points(spec["image_points_px"],"image_points_px",4)
    ground=points(spec["ground_points_m"],"ground_points_m",4)
    vi=points(spec["validation_image_px"],"validation_image_px",2)
    vg=points(spec["validation_ground_m"],"validation_ground_m",2)
    if len(image)!=len(ground) or len(vi)!=len(vg):
        raise ValueError("Each image point requires a matching ground point")
    size=spec["image_size"]
    if len(size)!=2 or min(size)<=0:
        raise ValueError("image_size must be [width,height]")
    all_pixels=np.vstack([image,vi])
    if np.any(all_pixels<0) or np.any(all_pixels[:,0]>=size[0]) or np.any(all_pixels[:,1]>=size[1]):
        raise ValueError("Points must lie inside image_size")
    ih=cv.convexHull(image.astype(np.float32))
    gh=cv.convexHull(ground.astype(np.float32))
    if cv.contourArea(ih)<100 or cv.contourArea(gh)<0.005:
        raise ValueError("Calibration points must span non-collinear image and ground areas")
    if not inside(ih,vi) or not inside(gh,vg):
        raise ValueError("Holdout points must lie within the calibration area")
    for p in vi:
        if np.min(np.linalg.norm(image-p,axis=1))<1.0:
            raise ValueError("Holdout points must differ from fitting points")
    h,_=cv.findHomography(image,ground,method=0)
    if h is None or not np.isfinite(h).all() or np.linalg.cond(h)>1e10:
        raise ValueError("Degenerate ground mapping")
    denominators=np.column_stack([image,np.ones(len(image))])@h[2]
    if min(denominators)*max(denominators)<=0:
        raise ValueError("Homography horizon crosses calibration area")
    for p in image:
        transform(h,np.asarray([p]))
    fit=np.linalg.norm(transform(h,image)-ground,axis=1)
    validation=np.linalg.norm(transform(h,vi)-vg,axis=1)
    limit=float(spec.get("max_validation_error_m",0.015))
    if not np.isfinite(limit) or limit<=0:
        raise ValueError("max_validation_error_m must be positive")
    if max(validation)>limit or max(fit)>limit:
        raise ValueError(f"Mapping error exceeds {limit} m; check correspondence, units and geometry")
    if spec.get("pixel_space") not in ("raw","undistorted"):
        raise ValueError("pixel_space must be raw or undistorted")
    scope=spec.get("scope","bench")
    frame=spec.get("frame_id","bench_ground")
    if scope not in ("bench","robot","synthetic"):
        raise ValueError("scope must be bench, robot or synthetic")
    if scope!="robot" and frame in ("base_link","base_footprint"):
        raise ValueError("Bench/synthetic calibration cannot claim a robot base frame")
    if spec["pixel_space"]=="undistorted" and not spec.get("intrinsics_id"):
        raise ValueError("Undistorted mapping requires intrinsics_id")
    result=dict(spec)
    result.pop('mapping_id',None)
    result.update(homography=h.tolist(),fit_max_error_m=float(max(fit)),validation_max_error_m=float(max(validation)),validation_rms_m=float(np.sqrt(np.mean(validation**2))),validated=True)
    result["mapping_id"]=identifier(result)
    return result


class GroundMapping:
    def __init__(self,path_or_value):
        self.value=load_json(path_or_value) if isinstance(path_or_value,(str,Path)) else path_or_value
        # Rebuild from correspondences rather than trusting a serialized validated flag.
        checked=build_mapping(self.value)
        self.value.update({k:checked[k] for k in ("homography","validated","validation_max_error_m")})
        self.value['mapping_id']=checked['mapping_id']
        self.h=np.asarray(checked["homography"],dtype=float)
        self.hull=cv.convexHull(np.asarray(checked["image_points_px"],np.float32))

    def measure(self,left,right,ys,settings,image_size,pixel_space,intrinsics_id):
        v=self.value
        if list(v["image_size"])!=list(image_size):
            raise ValueError("ground_resolution_mismatch")
        if v["pixel_space"]!=pixel_space:
            raise ValueError("ground_pixel_space_mismatch")
        if pixel_space=="undistorted" and v.get("intrinsics_id")!=intrinsics_id:
            raise ValueError("ground_intrinsics_mismatch")
        if v.get("mount_id")!=settings.mount_id:
            raise ValueError("ground_mount_id_mismatch")
        lp=np.column_stack([np.polyval(left,ys),ys])
        rp=np.column_stack([np.polyval(right,ys),ys])
        # partial_view: a tape leaving the image edge is measured on the rows where both lines are visible
        keep=np.array([inside(self.hull,[a,b]) for a,b in zip(lp,rp)])
        if keep.sum()<max(6,len(lp)//3):
            raise ValueError("outside_measured_ground_area")
        lp,rp=lp[keep],rp[keep]
        l,r=transform(self.h,lp),transform(self.h,rp)
        x=float(settings.lookahead_m)
        if not max(l[:,0].min(),r[:,0].min())<=x<=min(l[:,0].max(),r[:,0].max()):
            raise ValueError("lookahead_not_observed")
        if min(np.ptp(l[:,0]),np.ptp(r[:,0]))<0.03:
            raise ValueError("insufficient_ground_forward_span")
        lf,rf=np.polyfit(l[:,0],l[:,1],1),np.polyfit(r[:,0],r[:,1],1)
        width=float(np.polyval(lf,x)-np.polyval(rf,x))
        if abs(width-settings.lane_width_m)>settings.width_tolerance_m:
            raise ValueError("ground_lane_width_inconsistent")
        center=(lf+rf)/2
        # X forward, Y left; lane Y at a common forward lookahead.
        lateral=float(np.polyval(center,x))
        heading=float(np.arctan(center[0]))
        return dict(lateral_error_m=lateral,heading_error_rad=heading,lane_width_m=width,lookahead_m=x,frame_id=v["frame_id"],mapping_scope=v["scope"],mapping_id=v.get("mapping_id",checked_id(v)),metric_valid=True,metric_reason="ok",control_ready=bool(v["scope"]=="robot" and v.get("mount_verified") and v.get("on_robot_validated") and v["frame_id"] in ("base_link","base_footprint") and pixel_space=="undistorted"))


def checked_id(v):
    return identifier({k:x for k,x in v.items() if k!="mapping_id"})
