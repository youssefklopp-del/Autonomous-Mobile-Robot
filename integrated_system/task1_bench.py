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
    v.update(profile='task1_bench_k3',mount_id='fixed_webcam_A',threshold_mode='manual',threshold=130,roi_top=.31,roi_bottom=.382,lookahead_m=.85,lane_width_m=.386,target_lane='single',intrinsics_file=str(root/'calibration/webcam_k3_trial.json'),ground_file='')
    Config(**cfg['controller']).validate()
    Geometry(**cfg['geometry']).validate()
    out=Path(tempfile.mkdtemp(prefix='task1_bench_',dir=root/'integration'))
    for name,data in [('system.json',cfg),('vision.json',v)]:
        (out/name).write_text(json.dumps(data,indent=2))
    pipe=Pipeline(Settings.from_file(out/'vision.json'))
    if pipe.intrinsics['image_size']!=[640,480]: raise ValueError('Expected 640x480')
    print('Bench only. 0.386 m lane, 0.85 m lookahead. No validated ground map.',out,flush=True)
    return out
if __name__=='__main__':
    path=prepare()
    os.execvp('bash',['bash','tools/run_on_pi.sh','bench','1',str(path/'system.json')])
