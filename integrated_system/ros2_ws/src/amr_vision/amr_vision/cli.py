"""Offline/live workbench commands; no ROS installation needed."""
import argparse
import csv
from dataclasses import asdict
from datetime import datetime
import json
import os
from pathlib import Path
import platform
import sys
import time
import cv2 as cv
import numpy as np
from .core import Pipeline,Settings
from .geometry import build_mapping,load_json,transform


def write_json(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2,allow_nan=False),encoding='utf-8')


def save_image(path,frame):
    if not cv.imwrite(str(path),frame):raise RuntimeError(f'Cannot save {path}')


def load_settings(args):
    s=Settings.from_file(args.config) if getattr(args,'config',None) else Settings()
    for key in ('roi_top','roi_bottom','threshold','threshold_mode','target_lane'):
        if getattr(args,key,None) is not None:setattr(s,key,getattr(args,key))
    return s.validate()


def run(args):
    s=load_settings(args);pipeline=Pipeline(s)
    if args.display and sys.platform=='linux' and not (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
        raise ValueError('--display requires a desktop session; omit it over SSH')
    source=args.source
    still=Path(source).suffix.lower() in ('.png','.jpg','.jpeg')
    camera=source.isdigit() or source.startswith('/dev/')
    cap=None
    if still:
        frame=cv.imread(source)
        if frame is None:raise ValueError(f'Cannot read {source}')
    else:
        cap=cv.VideoCapture(int(source) if source.isdigit() else source,cv.CAP_V4L2 if camera and sys.platform=='linux' else cv.CAP_ANY)
        if not cap.isOpened():raise RuntimeError('Cannot open source; close Cheese/other camera nodes and check v4l2-ctl --list-devices')
        if camera:
            for prop,value in [(cv.CAP_PROP_FRAME_WIDTH,args.width),(cv.CAP_PROP_FRAME_HEIGHT,args.height),(cv.CAP_PROP_FPS,args.fps),(cv.CAP_PROP_BUFFERSIZE,1)]:cap.set(prop,value)
    show=args.display
    out=Path(args.out)/datetime.now().strftime('%Y%m%d_%H%M%S_%f');out.mkdir(parents=True)
    write_json(out/'effective_config.json',asdict(s))
    write_json(out/'environment.json',{'python':platform.python_version(),'opencv':cv.__version__,'platform':platform.platform(),'source':source,'stamp_source':'host_receipt' if camera else 'file_playback_host_receipt','scope':'bench_until_robot_validated'})
    count=valid_count=metric_count=0;times=[];start=time.monotonic();last_save=-1e9;failure=''
    last_frame_shape=None
    try:
        with (out/'estimates.jsonl').open('w',encoding='utf-8') as log:
            while time.monotonic()-start<args.seconds:
                if not still:
                    ok,frame=cap.read()
                    if not ok:
                        if camera:raise RuntimeError('Live camera read failed')
                        break
                stamp=time.time_ns();count+=1;last_frame_shape=[frame.shape[1],frame.shape[0]]
                result,overlay,mask=pipeline.process(frame,stamp,stamp)
                result.update(sequence=count,stamp_source='host_receipt' if camera else 'file_playback_host_receipt')
                log.write(json.dumps(result,allow_nan=False)+'\n')
                valid_count+=int(result['valid']);metric_count+=int(result['metric_valid']);times.append(result['processing_ms'])
                if count==1 or time.monotonic()-last_save>=1:
                    save_image(out/'latest_overlay.png',overlay);save_image(out/'latest_mask.png',mask)
                    if args.save_samples:
                        samples=out/'samples';samples.mkdir(exist_ok=True)
                        save_image(samples/f'{count:06d}_raw.png',frame)
                        save_image(samples/f'{count:06d}_overlay.png',overlay)
                        save_image(samples/f'{count:06d}_mask.png',mask)
                    print(json.dumps(result,allow_nan=False));last_save=time.monotonic()
                if show:
                    cv.imshow('AMR vision workbench - Q quit',overlay)
                    if cv.waitKey(1)&255==ord('q'):break
                if still:break
    except (RuntimeError,ValueError,cv.error) as e:
        failure=str(e);raise
    finally:
        if cap is not None:cap.release()
        if show:cv.destroyAllWindows()
        elapsed=time.monotonic()-start
        summary={'frames':count,'valid_frames':valid_count,'metric_valid_frames':metric_count,'valid_fraction':valid_count/count if count else 0,'elapsed_s':elapsed,'loop_fps':count/max(elapsed,1e-9),'actual_size':last_frame_shape,'processing_ms_mean':float(np.mean(times)) if times else None,'processing_ms_p95':float(np.percentile(times,95)) if times else None,'processing_ms_p99':float(np.percentile(times,99)) if times else None,'failure':failure,'timing_note':'Loop rate includes acquisition, processing and writes. processing_ms excludes acquisition, GUI and writes. No sensor-to-output latency measurement.'}
        write_json(out/'summary.json',summary)
        print('OUTPUT',out.resolve());print(json.dumps(summary,indent=2))


def scene(offset=0,tilt=0,boundaries=2,gap=False,shadow=False):
    image=np.full((480,640,3),220,np.uint8)
    xs=[220,420] if boundaries==2 else [120,320,520] if boundaries==3 else [220] if boundaries==1 else []
    for x in xs:
        cv.line(image,(round(x+offset-tilt),100),(round(x+offset+tilt),479),(15,15,15),8)
    if gap:image[330:338]=220
    if shadow:image[280:320]=(image[280:320]*.65).astype(np.uint8)
    return image


def synthetic_mapping():
    h=np.array([[0,-1/400,1.3],[-1/500,0,.64],[0,0,1]],float)
    fit=np.array([[20,40],[620,40],[620,479],[20,479]],float)
    hold=np.array([[100,100],[500,400]],float)
    spec={'image_size':[640,480],'image_points_px':fit.tolist(),'ground_points_m':transform(h,fit).tolist(),'validation_image_px':hold.tolist(),'validation_ground_m':transform(h,hold).tolist(),'pixel_space':'raw','scope':'synthetic','frame_id':'synthetic_ground','mount_id':'synthetic_mount','mount_verified':False,'on_robot_validated':False,'max_validation_error_m':.001,'intrinsics_id':''}
    return build_mapping(spec)


def demo(args):
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    mapping=synthetic_mapping();write_json(out/'synthetic_ground.json',mapping)
    demo_settings=Settings(profile='synthetic_unit_cases',roi_top=.55,roi_bottom=.92,mount_id='synthetic_mount',ground_file='synthetic_ground.json',smoothing_alpha=1)
    write_json(out/'demo_config.json',asdict(demo_settings))
    rows=[]
    cases=[('centered',0,0,2,'single',False,False),('lane_left',-40,0,2,'single',False,False),('lane_right',40,0,2,'single',False,False),('heading_left',0,30,2,'single',False,False),('gap',0,0,2,'single',True,False),('shadow',0,0,2,'single',False,True),('one_line',0,0,1,'single',False,False),('lost',0,0,0,'single',False,False),('two_lanes_unselected',0,0,3,'single',False,False),('target_left',0,0,3,'left',False,False),('target_right',0,0,3,'right',False,False)]
    for name,offset,tilt,n,target,gap,shadow in cases:
        image=scene(offset,tilt,n,gap,shadow)
        s=Settings(roi_top=.55,roi_bottom=.92,target_lane=target,mount_id='synthetic_mount',ground_file=str((out/'synthetic_ground.json').resolve()),smoothing_alpha=1)
        result,overlay,mask=Pipeline(s).process(image,1_000_000_000,1_000_000_000)
        for suffix,frame in [('',image),('_overlay',overlay),('_mask',mask)]:save_image(out/f'{name}{suffix}.png',frame)
        write_json(out/f'{name}.json',result)
        expected=n==2 or (n==3 and target!='single')
        expected_px=-offset-.5+(100 if target=='left' else -100 if target=='right' else 0) if tilt==0 else ''
        rows.append({'image':f'{name}.png','target_lane':target,'expected_valid':int(expected),'lateral_error_px':expected_px,'lateral_error_m':'','heading_error_rad':''})
        print(name,result['valid'],result['reason'],result.get('lateral_error_m'))
    with (out/'labels.csv').open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    write_json(out/'provenance.json',{'source':'synthetic_unit_scenarios','real_hardware_validation':False})


def evaluate(args):
    s=load_settings(args);labels_path=Path(args.labels);out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    errors={k:[] for k in ('lateral_error_px','lateral_error_m','heading_error_rad')}
    tp=fp=tn=fn=0;results=[]
    with labels_path.open(newline='',encoding='utf-8-sig') as f:
        for i,row in enumerate(csv.DictReader(f)):
            image=cv.imread(str(labels_path.parent/row['image']))
            if image is None:raise ValueError(f"Cannot read labeled image {row['image']}")
            s.target_lane=row.get('target_lane') or s.target_lane
            result,overlay,mask=Pipeline(s).process(image,(i+1)*1_000_000_000,(i+1)*1_000_000_000)
            expected=str(row['expected_valid']).lower() in ('1','true','yes')
            if str(row['expected_valid']).lower() not in ('1','true','yes','0','false','no'):
                raise ValueError('expected_valid must be 1/0 or true/false')
            if expected and result['valid']:tp+=1
            elif expected:fn+=1
            elif result['valid']:fp+=1
            else:tn+=1
            for k in errors:
                if expected and result['valid'] and row.get(k) not in (None,'') and result.get(k) is not None:
                    errors[k].append(float(result[k])-float(row[k]))
            results.append({'image':row['image'],'expected_valid':expected,**result})
    if not results:raise ValueError('Labels contain no samples')
    report={'samples':len(results),'metric_valid_predictions':sum(r['metric_valid'] for r in results),'true_valid':tp,'false_valid':fp,'true_invalid':tn,'missed_valid':fn,'source':'user_labeled_dataset; inspect labels provenance','errors':{k:{'count':len(v),'rmse':float(np.sqrt(np.mean(np.square(v)))) if v else None,'mae':float(np.mean(np.abs(v))) if v else None} for k,v in errors.items()}}
    write_json(out/'report.json',report)
    with (out/'predictions.jsonl').open('w',encoding='utf-8') as f:
        for r in results:f.write(json.dumps(r,allow_nan=False)+'\n')
    print(json.dumps(report,indent=2))


def undistort(args):
    image=cv.imread(args.image)
    if image is None:raise ValueError('Cannot read image')
    pipeline=Pipeline(Settings(intrinsics_file=args.intrinsics))
    corrected=pipeline.preprocess(image)
    out=Path(args.out);out.parent.mkdir(parents=True,exist_ok=True)
    save_image(out,corrected)
    write_json(out.with_suffix(out.suffix+'.json'),{'pixel_space':'undistorted','intrinsics_id':pipeline.intrinsics_id,'image_size':[image.shape[1],image.shape[0]],'camera_matrix':pipeline.intrinsics['camera_matrix'],'source_image':str(Path(args.image).resolve()),'remap_policy':'same K, same image size, no crop'})
    print('Corrected image saved. intrinsics_id='+pipeline.intrinsics_id)


def pick(args):
    image=cv.imread(args.image)
    if image is None:raise ValueError('Cannot read image')
    if sys.platform=='linux' and not (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
        raise ValueError('Point picker needs a desktop; measured point JSON can also be entered manually')
    chosen=[]
    def mouse(event,x,y,flags,param):
        if event==cv.EVENT_LBUTTONDOWN:chosen.append([float(x),float(y)])
        elif event==cv.EVENT_RBUTTONDOWN and chosen:chosen.pop()
    name='Pick 4 fitting points then >=2 independent holdouts; Q finish'
    cv.namedWindow(name);cv.setMouseCallback(name,mouse)
    try:
        while True:
            shown=image.copy()
            for i,(x,y) in enumerate(chosen):
                cv.circle(shown,(round(x),round(y)),5,(0,0,255),-1)
                cv.putText(shown,str(i+1),(round(x)+6,round(y)),cv.FONT_HERSHEY_SIMPLEX,.5,(0,0,255),1)
            cv.imshow(name,shown)
            if cv.waitKey(30)&255==ord('q'):break
    finally:cv.destroyAllWindows()
    if len(chosen)<6:raise ValueError('Need 4 fitting points and at least 2 different holdout points')
    world=[]
    print('Enter measured ground X forward, Y left in METERS. Do not guess coordinates.')
    for i,pixel in enumerate(chosen):
        values=[float(x) for x in input(f'Point {i+1}, pixel {pixel}, measured X Y: ').split()]
        if len(values)!=2 or not np.isfinite(values).all():raise ValueError('Need two finite measured values per point')
        world.append(values)
    spec={'image_size':[image.shape[1],image.shape[0]],'image_points_px':chosen[:4],'ground_points_m':world[:4],'validation_image_px':chosen[4:],'validation_ground_m':world[4:],'pixel_space':args.pixel_space,'intrinsics_id':args.intrinsics_id,'scope':'bench','frame_id':'bench_ground','mount_id':args.mount_id,'mount_verified':False,'on_robot_validated':False,'max_validation_error_m':.015}
    write_json(args.out,spec)
    print('Measured point file saved. Run ground command to validate it.')


def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='command',required=True)
    r=sub.add_parser('run');r.set_defaults(fn=run)
    r.add_argument('--source',default='/dev/video0');r.add_argument('--seconds',type=float,default=30)
    r.add_argument('--width',type=int,default=640);r.add_argument('--height',type=int,default=480);r.add_argument('--fps',type=float,default=15)
    r.add_argument('--display',action='store_true');r.add_argument('--save-samples',action='store_true');r.add_argument('--out',default='runs/workbench')
    e=sub.add_parser('evaluate');e.set_defaults(fn=evaluate);e.add_argument('--labels',required=True);e.add_argument('--out',default='results/evaluation')
    for a in (r,e):
        a.add_argument('--config');a.add_argument('--roi-top',type=float);a.add_argument('--roi-bottom',type=float);a.add_argument('--threshold',type=int)
        a.add_argument('--threshold-mode',choices=('manual','otsu'));a.add_argument('--target-lane',choices=('single','left','right'))
    d=sub.add_parser('demo');d.set_defaults(fn=demo);d.add_argument('--out',default='runs/workbench_demo')
    g=sub.add_parser('ground');g.add_argument('--points',required=True);g.add_argument('--out',required=True)
    g.set_defaults(fn=lambda a:write_json(a.out,build_mapping(load_json(a.points))))
    k=sub.add_parser('pick');k.set_defaults(fn=pick);k.add_argument('--image',required=True);k.add_argument('--out',default='calibration/bench_points.json')
    k.add_argument('--mount-id',default='temporary_mount_A');k.add_argument('--pixel-space',choices=('raw','undistorted'),default='raw');k.add_argument('--intrinsics-id',default='')
    u=sub.add_parser('undistort');u.set_defaults(fn=undistort)
    u.add_argument('--image',required=True);u.add_argument('--intrinsics',required=True);u.add_argument('--out',required=True)
    x=sub.add_parser('doctor');x.set_defaults(fn=lambda a:print(json.dumps({'python':sys.version,'platform':platform.platform(),'opencv':cv.__version__,'v4l2_backend':bool(cv.videoio_registry.hasBackend(cv.CAP_V4L2)),'ros_distro':os.getenv('ROS_DISTRO','not_sourced'),'display':bool(os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY'))},indent=2)))
    a=p.parse_args()
    try:
        numeric=[getattr(a,'seconds',1),getattr(a,'fps',1)]
        if not all(np.isfinite(x) and x>0 for x in numeric):raise ValueError('seconds and fps must be positive and finite')
        a.fn(a)
    except (ValueError,RuntimeError,OSError,KeyError,cv.error) as error:p.exit(1,f'ERROR: {error}\n')


if __name__=='__main__':main()
