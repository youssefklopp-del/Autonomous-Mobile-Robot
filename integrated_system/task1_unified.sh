#!/bin/bash
set -eo pipefail
cd "$HOME/Downloads/AMR_Integrated_System"
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
export ROS_DOMAIN_ID=87
python3 - <<'PY'
"""Generate isolated Task 1 bench configs and launch the project's bench nodes."""
import json,sys,os,tempfile
from pathlib import Path
root=Path.cwd()
for pkg in ('amr_system','amr_vision'):
    sys.path.insert(0,str(root/'ros2_ws/src'/pkg))
from amr_system.control import Config
from amr_system.odometry import Geometry
from amr_vision.core import Pipeline,Settings
def load(name):
    return json.loads((root/'integration'/name).read_text())
def prepare():
    cfg=load('system.bench.task1.json')
    v=load('vision.bench.task1.json')
    cfg.update(mode='bench',vision_config='vision.json')
    cfg['controller'].update(task=1,physical=False,hardware_verified=False,sensors_verified=False,track_verified=False,task_length=2.,speed=.1,lane_width=.386,lookahead=.85,robot_width=.24,robot_length=.28,base_to_front=.21,base_to_rear=.07)
    cfg['geometry'].update(wheel_radius_m=.0425,track_width_m=.20,ticks_per_revolution=1553)
    cfg['camera'].update(source='/dev/video0',width=640,height=480,fps=10.)
    cfg['driver']['port']='DISABLED_BENCH_ONLY'
    v.update(profile='task1_bench_k3',mount_id='fixed_webcam_A',threshold_mode='manual',threshold=130,min_coverage=.80,roi_top=.31,roi_bottom=.382,lookahead_m=.85,lane_width_m=.386,target_lane='single',intrinsics_file=str(root/'calibration/webcam_k3_trial.json'),ground_file='')
    Config(**cfg['controller']).validate()
    Geometry(**cfg['geometry']).validate()
    out=Path(tempfile.mkdtemp(prefix='task1_bench_',dir=root/'integration'))
    for name,data in [('system.json',cfg),('vision.json',v)]:
        (out/name).write_text(json.dumps(data,indent=2))
    pipe=Pipeline(Settings.from_file(out/'vision.json'))
    if pipe.intrinsics['image_size']!=[640,480]: raise ValueError('Expected 640x480')
    print('Bench only. 0.386 m lane, 0.85 m lookahead. No validated ground map.',out,flush=True)
    return out

def optimize(src):
    start=src.index('        for ci,x in enumerate(centers):')
    end=src.index('                d=abs(x-predicted)',start)
    return src[:start]+'''        for ti,t in enumerate(active):
            p=t["p"][-8:]
            predicted=p[-1][1]
            if len(p)>=3:
                n=len(p)
                sy=sum(v[0] for v in p)
                sx=sum(v[1] for v in p)
                denom=n*sum(r*r for r,u in p)-sy*sy
                if denom:
                    slope=(n*sum(r*u for r,u in p)-sy*sx)/denom
                    predicted=(sx+slope*(n*int(y)-sy))/n
            for ci,x in enumerate(centers):
'''+src[end:]

def stage(out):
    import shutil
    for pkg in ('amr_system','amr_vision'):
        shutil.copytree(root/'ros2_ws/src'/pkg/pkg,out/pkg,ignore=shutil.ignore_patterns('__pycache__'))
    def edit(name,fn):
        p=out/name
        s=fn(p.read_text())
        compile(s,str(p),'exec')
        p.write_text(s)
    edit('amr_vision/core.py',lambda s:optimize(s).replace('if self.ground:', 'self.preview_pair=(left,right,ys,stamp_ns)\n                    if self.ground:'))
    edit('amr_vision/ros_node.py',lambda s:s.replace("'publish_debug',True","'publish_debug',False").replace('self.publish_result(result)','''self.publish_result(result)
            if result['valid'] and hasattr(self.pipeline,'preview_pair'):
                from preview import record
                record(*self.pipeline.preview_pair)'''))
    edit('amr_system/nodes.py',lambda s:s.replace('def on_enable(self, msg):','def on_enable(self, msg):\n        if msg.data: return'))
    def instrument(src):
        key="cmd = self.control.tick(time.monotonic())"
        marker="status = dict(state=cmd.state,"
        if src.count(key)!=1 or src.count(marker)!=1: raise RuntimeError('Unexpected controller version')
        return src.replace(key,"""sample_now = time.monotonic()
        cmd = self.control.tick(sample_now)
        obs = self.control.lane
        rx_ms = wait_ms = total_ms = None
        if obs is not None and math.isfinite(obs.source_age):
            rx_ms = obs.source_age*1000
            wait_ms = (sample_now-obs.time)*1000
            total_ms = max(0.,rx_ms)+wait_ms""").replace(marker,"status = dict(tick_at=sample_now,rx_ms=rx_ms,wait_ms=wait_ms,total_ms=total_ms,state=cmd.state,")
    def state_trace(src):
        key="self.control.fail('state_frame_profile_or_stamp_mismatch')"
        if src.count(key)!=1:raise RuntimeError('Unexpected state check')
        return src.replace(key,key+"""
            import json as trace_json
            from pathlib import Path as TracePath
            first=TracePath('state_reject.json')
            if not first.exists():
                info=dict(age_ms=age*1000,frame=m.header.frame_id,physical=m.physical,mode=self.mode,seq=m.feedback_seq,link=m.link_ready,fault=m.fault,monotonic_s=now)
                first.write_text(trace_json.dumps(info))
                self.get_logger().error('STATE_REJECT '+trace_json.dumps(info))""")
    edit('amr_system/nodes.py',lambda src:state_trace(instrument(src)))
    def instrument_camera(src):
        return src.replace('import json','import json, time, cv2').replace('self.bridge = CvBridge()',"""self.trace=open('camera_ticks.csv','w',buffering=1)
        self.get_logger().info(f'Negotiated FPS={self.camera.reported_fps}, format={int(self.camera.capture.get(cv2.CAP_PROP_FOURCC)).to_bytes(4,"little")!r}')
        self.bridge = CvBridge()""").replace('frame = self.camera.read()',"""t0=time.monotonic()
        frame = self.camera.read()
        t1=time.monotonic()""").replace('self.pub.publish(m)',"""self.pub.publish(m)
        print(t0,t1,time.monotonic(),m.header.stamp.sec*1000000000+m.header.stamp.nanosec,file=self.trace)""")
    edit('amr_system/camera_node.py',instrument_camera)
    edit('amr_vision/ros_node.py',lambda s:s.replace('self.publish_result(result)',"""self.publish_result(result)
            if result['reason'] in ('ambiguous_lane_selection','insufficient_boundaries') and getattr(self,'saved',0)<3:
                self.saved=getattr(self,'saved',0)+1
                cv.imwrite(f'failure_{self.saved}.jpg',overlay)
                cv.imwrite(f'mask_{self.saved}.png',mask)"""))
    (out/'preview.py').write_text("""
import cv2 as cv,numpy as np,os
H=cv.findHomography(np.float64([[20.4,208.5],[593.7,185],[143.1,144.4],[464.2,131.3]]),np.float64([[.70,.24],[.70,-.24],[1.05,.24],[1.05,-.24]]))[0]
hull=cv.convexHull(np.float32([[20.4,208.5],[593.7,185],[143.1,144.4],[464.2,131.3]]))
log=open(os.environ['TRIAL_LOG'],'w',buffering=1)
def record(left,right,ys,stamp):
    vals=[]
    for fit in (left,right):
        pts=np.column_stack((np.polyval(fit,ys),ys))
        if any(cv.pointPolygonTest(hull,(float(x),float(y)),False)<0 for x,y in pts):return
        x,y=cv.perspectiveTransform(pts[None],H)[0].T
        if not min(x)<=.85<=max(x):return
        vals.append(np.polyval(np.polyfit(x,y,1),.85))
    print(stamp,1000*(vals[0]-vals[1]),500*sum(vals),file=log)
""")

def monitor(out):
    import rclpy,time,subprocess,signal
    from collections import Counter
    import numpy as np
    from amr_vision_msgs.msg import LaneEstimate
    from std_msgs.msg import String
    procs=[]
    env=dict(os.environ,TRIAL_LOG=str(out/'preview.txt'))
    rclpy.init()
    node=rclpy.create_node('task1_observer')
    samples=[];frames=[];ticks=[];states=Counter()
    def lane(m):
        ts=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
        frames.append((time.monotonic(),(node.get_clock().now().nanoseconds-ts)*1e-9,ts,m.processing_ms,m.source_age_s,m.reason,m.valid))
    def tick():
        if frames:ticks.append(frames[-1][1]+(time.monotonic()-frames[-1][0]))
    def status(m):
        d=json.loads(m.data)
        samples.append((d['tick_at'],d['rx_ms'],d['wait_ms'],d['total_ms']))
        states[(d['mode'],d['state'],d['reason'])]+=1
    node.create_subscription(LaneEstimate,'/vision/lane',lane,10)
    node.create_subscription(String,'/control/status',status,10)
    node.create_timer(.05,tick)
    try:
        for module,fn,config in [('amr_system.nodes','driver_main','system'),('amr_system.nodes','control_main','system'),('amr_vision.ros_node','main','vision'),('amr_system.camera_node','main','system')]:
            code=f'import cv2;cv2.setNumThreads(1);from {module} import {fn};{fn}()'
            args=['--ros-args','-p',f'config_file:={out}/{config}.json']
            if config=='system' and module.endswith('nodes'):args+=['-p','mode:=bench']
            procs.append(subprocess.Popen([sys.executable,'-c',code,*args],cwd=out,env=env,start_new_session=True))
        start=time.monotonic()
        while time.monotonic()-start<20 and not any(f[-1] for f in frames):
            if any(p.poll()!=None for p in procs):raise RuntimeError('Node exited')
            rclpy.spin_once(node,timeout_sec=.1)
        if not any(f[-1] for f in frames):raise RuntimeError('No valid lane within 20s. Check camera and tape.')
        samples.clear();frames.clear();ticks.clear();states.clear()
        print('Observing 60 seconds...',flush=True)
        start=time.monotonic()
        while time.monotonic()-start<60:
            if any(p.poll()!=None for p in procs):raise RuntimeError('Node exited')
            rclpy.spin_once(node,timeout_sec=.1)
    finally:
        for p in procs:
            if p.poll()==None:p.send_signal(signal.SIGINT)
        for p in procs:
            try:p.wait(3)
            except subprocess.TimeoutExpired:p.kill();p.wait()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    lines=[]
    def show(*a):lines.append(' '.join(map(str,a)))
    def stats(name,a):
        a=np.array(a);a=a[np.isfinite(a)]
        if len(a):show(name,'median/p95/max ms',np.round(np.percentile(a,[50,95,100]),1))
    show('Valid / total:',sum(f[-1] for f in frames),len(frames),Counter(f[5] for f in frames))
    raw=[f for f in frames if np.isfinite(f[3])]
    stats('Processed source stamp gaps',np.diff([f[2] for f in raw])*1e-6)
    stats('Before processing',[1000*f[4] for f in raw])
    stats('Processing',[f[3] for f in raw])
    stats('Receipt age including timeouts',[1000*f[1] for f in frames])
    stats('20 Hz age',np.array(ticks)*1000)
    show('Over 350ms:',sum(x>.35 for x in ticks),'/',len(ticks),'Controller:',states)
    usable=[r for r in samples if r[3] is not None]
    stats('Controller tick gaps',np.diff([r[0] for r in samples])*1000)
    if usable:
        stats('Controller lane age at tick',[r[3] for r in usable])
        worst=max(usable,key=lambda r:r[3])
        show('Worst tick: time s, age on arrival ms, wait ms, total ms',np.round([worst[0]-start,*worst[1:]],2))
        show('Controller >350ms',sum(r[3]>350 for r in usable),'/',len(usable),'negative at receipt',sum(r[1]<0 for r in usable),'missing',len(samples)-len(usable))
    else:show('INCONCLUSIVE: no controller age data')
    import csv
    with (out/'ticks.csv').open('w',newline='') as stream:
        w=csv.writer(stream); w.writerow(['time_s','arrival_age_ms','wait_ms','total_ms'])
        w.writerows((t-start,*r) for t,*r in samples)
    path=out/'camera_ticks.csv'
    if path.exists() and path.stat().st_size:
        records=[line.split() for line in path.read_text().splitlines()]
        rows=np.array([[float(a),float(b),float(c),int(ns)] for a,b,c,ns in records],dtype=object)
        rows=rows[(rows[:,0]>=start)&(rows[:,2]<=start+60)]
        if len(rows)>1:
            begin,end,pub,stamp=rows.T
            begin,end,pub=map(lambda a:a.astype(float),(begin,end,pub))
            stats('Camera read',(end-begin)*1000)
            stats('Bridge and publish',(pub-end)*1000)
            stats('Between callbacks idle',(begin[1:]-pub[:-1])*1000)
            stats('Camera publish gaps',np.diff(pub)*1000)
            j=int(np.argmax(np.diff(pub)))+1
            show('Worst publish gap: seconds, idle/read/publish ms',np.round([pub[j]-start,(begin[j]-pub[j-1])*1000,(end[j]-begin[j])*1000,(pub[j]-end[j])*1000],2))
            seen={f[2] for f in raw}
            show('Camera published, unmatched source stamps (incl edges)',len(rows),sum(t not in seen for t in stamp))
    reject=out/'state_reject.json'
    show('First state rejection:',reject.read_text() if reject.exists() else 'none recorded')
    show('Failure previews:',len(list(out.glob('failure_*.jpg'))))
    show('Experimental only. Mapping failed 15 mm check. No metric output to control.')
    path=out/'preview.txt'
    if path.exists() and path.stat().st_size:
        a=np.loadtxt(path,ndmin=2)
        show('Preview incl startup: n, mean width, offset mm',len(a),np.round(a[:,1:].mean(0),2))
    (out/'report.txt').write_text('\n'.join(lines))
    import zipfile
    archive=out.with_suffix('.zip')
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
        for f in out.iterdir():
            if f.is_file() and f.suffix in ('.txt','.csv','.jpg','.png','.json'):z.write(f,f.name)
    print('\n'.join(lines),archive,sep='\n')

if __name__=='__main__':
    out=prepare()
    stage(out)
    monitor(out)
PY
