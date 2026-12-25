"""Image perception with explicit invalid output; usable without ROS."""
from dataclasses import dataclass,fields
import math
from pathlib import Path
import time
import cv2 as cv
import numpy as np
from .geometry import GroundMapping,identifier,load_json,transform,inside


@dataclass
class Settings:
    profile: str="bench_unmounted"
    mount_id: str="temporary_mount_A"
    roi_top: float=0.38
    roi_bottom: float=0.53
    threshold_mode: str="manual"
    threshold: int=75
    rows: int=32
    min_coverage: float=0.65
    max_residual_px: float=6.0
    target_lane: str="single"
    timeout_s: float=0.5
    smoothing_alpha: float=0.45
    lookahead_m: float=0.4
    lane_width_m: float=0.4
    width_tolerance_m: float=0.08
    intrinsics_file: str=""
    ground_file: str=""
    tracking_tolerance_m: float=0.10

    def validate(self):
        numeric=[getattr(self,f.name) for f in fields(self) if isinstance(getattr(self,f.name),(int,float))]
        if not all(math.isfinite(x) for x in numeric):
            raise ValueError("Non-finite numeric configuration")
        if not 0<=self.roi_top<self.roi_bottom<=1 or self.roi_bottom-self.roi_top<0.06:
            raise ValueError("Invalid ROI band")
        if self.threshold_mode not in ("manual","otsu","blackhat") or not 1<=self.threshold<=254:
            raise ValueError("Invalid threshold configuration")
        if not isinstance(self.rows,int) or not isinstance(self.threshold,int) or not 12<=self.rows<=120 or not 0.5<=self.min_coverage<=1 or self.max_residual_px<=0:
            raise ValueError("Invalid geometry acceptance settings")
        if self.target_lane not in ("single","left","right","tracked"):
            raise ValueError("target_lane must be single, left, right or tracked")
        if not 0 < self.tracking_tolerance_m < self.lane_width_m/2:
            raise ValueError('tracking tolerance must be less than half a lane')
        if self.timeout_s<=0 or not 0<self.smoothing_alpha<=1 or min(self.lookahead_m,self.lane_width_m,self.width_tolerance_m)<=0:
            raise ValueError("Invalid timing, smoothing or metric configuration")
        return self

    @classmethod
    def from_file(cls,path):
        path=Path(path)
        value=load_json(path)
        allowed={f.name for f in fields(cls)}
        unknown=set(value)-allowed
        if unknown:
            raise ValueError(f"Unknown configuration keys: {sorted(unknown)}")
        for key in ("intrinsics_file","ground_file"):
            if value.get(key) and not Path(value[key]).is_absolute():
                value[key]=str((path.parent/value[key]).resolve())
        return cls(**value).validate()


def invalid(reason,settings,stamp_ns=0):
    return dict(valid=False,reason=reason,metric_valid=False,metric_reason="no_valid_lane",control_ready=False,confidence=0.0,confidence_kind="uncalibrated_heuristic",lateral_error_px=None,heading_image_rad=None,lateral_error_m=None,heading_error_rad=None,frame_id="image",mapping_scope="none",mapping_id="",lookahead_m=settings.lookahead_m,target_lane=settings.target_lane,boundary_count=0,boundary_rows=0,sampled_rows=settings.rows,source_stamp_ns=int(stamp_ns),profile=settings.profile,mount_id=settings.mount_id)


def row_centers(mask_row,width):
    xs=np.flatnonzero(mask_row)
    if not len(xs):return []
    groups=np.split(xs,np.flatnonzero(np.diff(xs)>1)+1)
    return [float(np.mean(g)) for g in groups if 2<=len(g)<=max(8,int(width*0.10))]


def robust_fit(samples,max_error):
    data=np.asarray(samples,dtype=float)
    keep=np.ones(len(data),dtype=bool)
    for _ in range(3):
        if keep.sum()<4:return None
        fit=np.polyfit(data[keep,0],data[keep,1],1)
        error=np.abs(data[:,1]-np.polyval(fit,data[:,0]))
        median=np.median(error[keep]);mad=np.median(np.abs(error[keep]-median))
        keep=error<=max(2.0,median+3*1.4826*mad)
    if keep.sum()<4:return None
    fit=np.polyfit(data[keep,0],data[keep,1],1)
    residual=float(np.sqrt(np.mean((data[keep,1]-np.polyval(fit,data[keep,0]))**2)))
    return (fit,residual,int(keep.sum())) if residual<=max_error else None


def segment(frame,s):
    h,w=frame.shape[:2]
    top=int(s.roi_top*h);bottom=min(h-1,int(s.roi_bottom*h))
    if bottom-top<32:raise ValueError("ROI must span at least 32 rows")
    gray=cv.GaussianBlur(cv.cvtColor(frame,cv.COLOR_BGR2GRAY),(5,5),0)
    region=gray[top:bottom+1]
    if s.threshold_mode=="otsu":
        threshold,roi=cv.threshold(region,0,255,cv.THRESH_BINARY_INV|cv.THRESH_OTSU)
    elif s.threshold_mode=="blackhat":
        # Tape = thin dark stripe compared with the floor beside it, so shade and tile colour do not matter.
        # In this mode `threshold` is the minimum contrast, not a gray level.
        threshold=s.threshold
        kernel=np.ones((1,int(31*w/640)|1),np.uint8)
        roi=np.uint8(cv.morphologyEx(region,cv.MORPH_BLACKHAT,kernel)>threshold)*255
    else:
        threshold=s.threshold
        roi=np.uint8(region<threshold)*255
    roi=cv.morphologyEx(roi,cv.MORPH_CLOSE,np.ones((3,3),np.uint8))
    roi=cv.morphologyEx(roi,cv.MORPH_OPEN,np.ones((3,3),np.uint8))
    mask=np.zeros((h,w),np.uint8);mask[top:bottom+1]=roi
    ys=np.linspace(bottom,top,s.rows).astype(int)
    tracks=[];clutter=0
    for row_index,y in enumerate(ys):
        centers=row_centers(mask[y]>0,w)
        if len(centers)>10:clutter+=1;continue
        active=[t for t in tracks if row_index-t["last"]<=4]
        preds=[]  # one prediction per active track per row (was recomputed for every centre)
        for t in active:
            predicted=t["p"][-1][1]
            if len(t["p"])>=3:
                arr=np.asarray(t["p"])[-8:]
                predicted=float(np.polyval(np.polyfit(arr[:,0],arr[:,1],1),y))
            preds.append(predicted)
        pairs=[]
        for ci,x in enumerate(centers):
            for ti,predicted in enumerate(preds):
                d=abs(x-predicted)
                if d<max(15,w*0.08):pairs.append((d,ci,ti))
        used_c=set();used_t=set()
        for _,ci,ti in sorted(pairs):
            if ci in used_c or ti in used_t:continue
            active[ti]["p"].append((int(y),centers[ci]));active[ti]["last"]=row_index
            used_c.add(ci);used_t.add(ti)
        for ci,x in enumerate(centers):
            if ci not in used_c:tracks.append({"p":[(int(y),x)],"last":row_index})
    accepted=[]
    min_count=math.ceil(s.rows*s.min_coverage)
    for t in tracks:
        if len(t["p"])<min_count:continue
        fit=robust_fit(t["p"],s.max_residual_px*w/640)
        if fit and fit[2]>=min_count:accepted.append(fit)
    accepted.sort(key=lambda x:np.polyval(x[0],bottom))
    return accepted,mask,ys,float(threshold),clutter


class Pipeline:
    def __init__(self,settings):
        self.settings=settings.validate()
        self.ground=GroundMapping(settings.ground_file) if settings.ground_file else None
        self.intrinsics=load_json(settings.intrinsics_file) if settings.intrinsics_file else None
        if self.intrinsics:
            k=np.asarray(self.intrinsics['camera_matrix'],float);d=np.asarray(self.intrinsics['distortion_coefficients'],float)
            if k.shape!=(3,3) or not np.isfinite(k).all() or not np.isfinite(d).all() or k[0,0]<=0 or k[1,1]<=0:
                raise ValueError("Invalid intrinsics")
            self.intrinsics_id=self.intrinsics.get('calibration_id',identifier(self.intrinsics))
        else:self.intrinsics_id=""
        self.maps=None;self.last_stamp=None;self.last_now=None;self.smooth=None;self.last_target=settings.target_lane
        self.tracking_hint = None

    def set_target(self,target):
        if target not in ('single','left','right','tracked'):raise ValueError("Unknown target lane")
        if target == self.settings.target_lane:return
        self.settings.target_lane=target
        self.smooth=None

    def timeout(self,stamp_ns=0):
        self.smooth=None
        return invalid('image_timeout',self.settings,stamp_ns)

    def preprocess(self,frame):
        if self.intrinsics is None:return frame
        size=(frame.shape[1],frame.shape[0])
        if list(size)!=list(self.intrinsics['image_size']):raise ValueError('intrinsics_resolution_mismatch')
        if self.maps is None:
            k=np.asarray(self.intrinsics['camera_matrix'],float);d=np.asarray(self.intrinsics['distortion_coefficients'],float)
            self.maps=cv.initUndistortRectifyMap(k,d,None,k,size,cv.CV_32FC1)
        return cv.remap(frame,*self.maps,cv.INTER_LINEAR)

    def pick_pair(self,boundaries,ys,frame,s,ref,tol):
        size=[frame.shape[1],frame.shape[0]];space='undistorted' if self.intrinsics else 'raw';yy=np.sort(ys)
        slopes=[]
        for b in boundaries:
            try:
                g=transform(self.ground.h,np.column_stack([np.polyval(b[0],yy),yy]))
                slopes.append(float(np.polyfit(g[:,0],g[:,1],1)[0]))
            except (ValueError,np.linalg.LinAlgError):slopes.append(None)
        cands=[]
        for i in range(len(boundaries)):
            for j in range(i+1,len(boundaries)):
                if slopes[i] is None or slopes[j] is None or abs(slopes[i]-slopes[j])>0.12:continue
                try:m=self.ground.measure(boundaries[i][0],boundaries[j][0],yy,s,size,space,self.intrinsics_id)
                except ValueError:continue
                d=abs(m['lateral_error_m']-ref)
                if d<=tol:cands.append((d+2*abs(m['lane_width_m']-s.lane_width_m),[boundaries[i],boundaries[j]]))
        if not cands:return None,'target_lane_not_observable'
        cands.sort(key=lambda c:c[0])
        if len(cands)>1 and cands[1][0]-cands[0][0]<0.02:return None,'ambiguous_lane_selection'
        return cands[0][1],None

    def single_tape(self,boundaries,ys,frame,s,ref,tol):
        # single_tape: only one tape in view (robot over or near a tape, e.g. after a lane change): the lane centre
        # is half a lane to one side of it; take the side nearest the pose-predicted centre
        v=self.ground.value;yy=np.sort(ys);x=float(s.lookahead_m);cands=[]
        if list(v["image_size"])!=[frame.shape[1],frame.shape[0]] or v.get("mount_id")!=s.mount_id:return None
        for b in boundaries:
            pts=np.column_stack([np.polyval(b[0],yy),yy])
            keep=np.array([inside(self.ground.hull,[q]) for q in pts])
            if keep.sum()<max(6,len(pts)//3):continue
            try:g=transform(self.ground.h,pts[keep])
            except ValueError:continue
            if np.ptp(g[:,0])<0.03:continue
            lf=np.polyfit(g[:,0],g[:,1],1)
            if abs(lf[0])>0.35:continue  # reflections and seams cross at steep angles
            yl=float(np.polyval(lf,x))
            for side in (-1,1):
                c=yl+side*s.lane_width_m/2
                if abs(c-ref)<=tol:cands.append((abs(c-ref),c,float(np.arctan(lf[0])),b))
        if not cands:return None
        cands.sort(key=lambda c:c[0])
        if len(cands)>1 and cands[1][0]-cands[0][0]<0.05 and abs(cands[1][1]-cands[0][1])>0.05:return None
        d,c,hd,b=cands[0]
        return dict(valid=True,confidence=float(0.9*b[2]/s.rows),lateral_error_m=c,heading_error_rad=hd,lane_width_m=s.lane_width_m,
            lookahead_m=x,frame_id=v["frame_id"],mapping_scope=v["scope"],mapping_id=v.get("mapping_id",""),metric_valid=True,
            metric_reason="single_tape",boundary_rows=int(b[2]),control_ready=bool(v["scope"]=="robot" and v.get("mount_verified")
            and v.get("on_robot_validated") and v["frame_id"] in ("base_link","base_footprint") and self.intrinsics is not None))

    def process(self,frame,stamp_ns,now_ns=None):
        s=self.settings;start=time.perf_counter()
        now_ns=time.time_ns() if now_ns is None else now_ns
        if self.last_now is not None and now_ns<self.last_now:
            self.last_stamp=None;self.smooth=None
        self.last_now=now_ns
        result=invalid('no_lane',s,stamp_ns)
        age=(now_ns-stamp_ns)/1e9;result['source_age_s']=float(age)
        overlay=frame.copy();mask=np.zeros(frame.shape[:2],np.uint8)
        if age>s.timeout_s:result['reason']='stale_image'
        elif age<-.05:result['reason']='future_timestamp'
        elif self.last_stamp is not None and stamp_ns<=self.last_stamp:result['reason']='out_of_order_frame'
        else:
            if self.last_stamp is not None and (stamp_ns-self.last_stamp)/1e9>s.timeout_s:self.smooth=None
            self.last_stamp=stamp_ns
            frame=self.preprocess(frame);overlay=frame.copy()
            boundaries,mask,ys,threshold,clutter=segment(frame,s)
            result.update(boundary_count=len(boundaries),threshold_used=threshold,roi_rows_px=[int(min(ys)),int(max(ys))])
            pair=None
            if clutter>len(ys)*.2:result['reason']='excessive_clutter'
            elif len(boundaries)<2:result['reason']='insufficient_boundaries'
            elif s.target_lane == 'tracked':
                # Pair identity requires a fresh pose-predicted metric centre. Any two lines may form the
                # pair (reflections on a polished floor add extra dark lines between the tapes).
                if self.ground and self.tracking_hint is not None and math.isfinite(self.tracking_hint) and len(boundaries) <= 6:
                    pair,why = self.pick_pair(boundaries,ys,frame,s,self.tracking_hint,s.tracking_tolerance_m)
                    if pair is None:result['reason']='tracked_lane_not_observable' if why=='target_lane_not_observable' else 'ambiguous_tracked_lane'
                else:result['reason']='tracked_lane_not_observable'
            elif s.target_lane=='single' and len(boundaries)==2:pair=boundaries
            elif s.target_lane in ('left','right') and len(boundaries)==3 and not self.ground:
                pair=boundaries[:2] if s.target_lane=='left' else boundaries[1:]
            elif s.target_lane in ('left','right') and self.ground and len(boundaries) <= 6:
                # pick_start: the robot starts centred in its lane, so choose the parallel, lane-width pair
                # whose centre is nearest the robot (works with 2 or 3 tapes visible and extra reflections).
                pair,why = self.pick_pair(boundaries,ys,frame,s,0.0,0.15)
                if pair is None:result['reason']=why
            elif len(boundaries)>3 or s.target_lane=='single':result['reason']='ambiguous_lane_selection'
            else:result['reason']='target_lane_not_observable'
            if pair is not None:
                left,right=pair[0][0],pair[1][0]
                widths=np.polyval(right,ys)-np.polyval(left,ys)
                if widths.min()<.12*frame.shape[1] or widths.max()>.98*frame.shape[1]:
                    result['reason']='inconsistent_boundary_separation'
                else:
                    center=(left+right)/2;near=float(max(ys));far=float(min(ys))
                    offset=(frame.shape[1]-1)/2-float(np.polyval(center,near))
                    angle=math.atan2(float(np.polyval(center,near)-np.polyval(center,far)),near-far)
                    coverage=min(pair[0][2],pair[1][2])/s.rows
                    residual=max(pair[0][1],pair[1][1])
                    confidence=coverage*max(0,1-residual/(2*s.max_residual_px*frame.shape[1]/640))
                    result.update(valid=True,reason='ok',confidence=float(confidence),raw_lateral_error_px=float(offset),lateral_error_px=float(offset),heading_image_rad=float(angle),boundary_rows=min(pair[0][2],pair[1][2]),sample_row_px=near,boundary_fit_rms_px=residual,metric_reason='ground_mapping_not_loaded')
                    if self.ground:
                        try:
                            result.update(self.ground.measure(left,right,np.sort(ys),s,[frame.shape[1],frame.shape[0]],'undistorted' if self.intrinsics else 'raw',self.intrinsics_id))
                        except ValueError as e:result['metric_reason']=str(e)
                    for fit,color in [(left,(0,220,0)),(right,(0,220,0)),(center,(0,0,255))]:
                        cv.line(overlay,(round(np.polyval(fit,far)),round(far)),(round(np.polyval(fit,near)),round(near)),color,2)
                    values=np.array([result['lateral_error_px'],result['heading_image_rad']],float)
                    if self.last_target!=s.target_lane:self.smooth=None
                    self.smooth=values if self.smooth is None else s.smoothing_alpha*values+(1-s.smoothing_alpha)*self.smooth
                    result['lateral_error_px']=float(self.smooth[0]);result['heading_image_rad']=float(self.smooth[1])
                    result['pixel_smoothing']='ema_current_valid_frames_only'
            if (pair is None and s.target_lane=='tracked' and self.ground and self.tracking_hint is not None
                    and math.isfinite(self.tracking_hint) and 1<=len(boundaries)<=4):
                one=self.single_tape(boundaries,ys,frame,s,self.tracking_hint,min(0.155,s.tracking_tolerance_m))
                if one is not None:result.update(one);result['reason']='ok'
            if 'roi_rows_px' in result:
                cv.rectangle(overlay,(0,result['roi_rows_px'][0]),(frame.shape[1]-1,result['roi_rows_px'][1]),(255,200,0),1)
        self.last_target=s.target_lane
        if not result['valid']:self.smooth=None
        cv.rectangle(overlay,(0,0),(frame.shape[1]-1,35),(0,0,0),-1)
        label=f"{result['valid']} {result['reason']} target={s.target_lane}"
        cv.putText(overlay,label,(8,23),cv.FONT_HERSHEY_SIMPLEX,.5,(0,220,0) if result['valid'] else (0,0,255),1,cv.LINE_AA)
        result['processing_ms']=(time.perf_counter()-start)*1000
        return result,overlay,mask
