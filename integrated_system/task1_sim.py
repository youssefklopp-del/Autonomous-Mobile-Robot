"""Task 1 synthetic test only. Run from the AMR root. No ROS or serial."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path('ros2_ws/src/amr_system').resolve()))
from amr_system.control import Config,Controller,Sensors
from amr_system.mock import MockTransport
from amr_system.driver import Driver
from amr_system.odometry import Geometry,Estimator

def run(offset,loss=False,look=.85):
    cfg=Config(task=1,physical=False,task_length=2.,speed=.1,robot_length=.28,base_to_front=.21,base_to_rear=.07,robot_width=.24,lane_width=.386,lookahead=.85,obstacle_sensor='ir',ir_min_detection_m=.3,front_sensor_x=.21)
    g=Geometry(wheel_radius_m=.0425,track_width_m=.2,ticks_per_revolution=1553)
    peer=MockTransport(g,1,'ir',.3)
    peer.y=offset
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
            assert driver.arm(True,t)
            ctrl.enable(True,t)
        if step%15==0 and not (loss and t>=3):
            l=peer.lane(t,ctrl.expected_target(),0,look)
            l.width=.386
            l.x,l.y,l.yaw=od.x,od.y,od.yaw
            ctrl.set_lane(l)
        if step%5: continue
        cmd=ctrl.tick(t)
        driver.set_command(cmd.v,cmd.w,t)
        if cmd.state=='FOLLOW' and first is None:first=cmd.w
        if cmd.state in ('FAULT','COMPLETE'):break
    driver.close(t)
    print(offset,loss,look,cmd.state,cmd.reason,round(t,2),round(peer.x,4),round(peer.y,5),first,cmd.v,cmd.w)
    return cmd,peer,first

if __name__=='__main__':
    print('start_y loss lookahead state reason seconds x y first_w final_v final_w')
    for y in [0,.03,-.03]:
        u,p,w=run(y)
        assert u.state=='COMPLETE' and abs(p.y)<.005 and u.v==u.w==0 and (not y or w*y<0)
    assert run(0,True)[0].state=='FAULT'
    assert run(0,look=.4)[1].x==0
