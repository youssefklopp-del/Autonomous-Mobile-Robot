#!/usr/bin/env python3
"""Run the actual controller/protocol/estimator against the software ESP peer."""
from dataclasses import asdict
import argparse
import csv
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/amr_system'))
from amr_system.control import Config, Controller, Sensors
from amr_system.driver import Driver
from amr_system.mock import MockTransport
from amr_system.odometry import Geometry, Estimator


def run(task=1, out=None, disturbance=False, injection=None, obstacles=None, blind_finish=0.0, gap_bridge=0.0):
    c = Config(task=task, blind_finish=blind_finish, gap_bridge=gap_bridge)
    g = Geometry()
    ctrl = Controller(c)
    peer = MockTransport(g, task, c.obstacle_sensor, c.ir_min_detection_m)
    if obstacles is not None:
        peer.obstacles = obstacles
    driver = Driver(peer)
    odom = Estimator(g)
    rows, transitions = [], []
    enabled = False
    next_image = 0.0
    last_state = None
    max_follow_error = 0.0
    minimum_obstacle_clearance = 100.0
    injected = False
    for step in range(1, 6001):
        now = step*0.02
        peer.advance(now)
        if injection and enabled and now > 3 and not injected:
            if injection == 'feedback_loss':
                peer.drop_feedback = True
            elif injection == 'esp_reboot':
                peer.boot_id = 'software-reboot'
            elif injection == 'estop':
                peer.estop = True
            injected = True
        for f in driver.tick(now):
            odom.update(f['sample_ms']/1000, f['left_ticks'], f['right_ticks'], f['gyro_z_radps'])
            ctrl.set_sensors(Sensors(now, odom.x, odom.y, odom.yaw, f['gyro_z_radps'],
                                    f['front_m'] if f['front_m'] is not None else float('nan'), f['range_valid'], f['estop'],
                                    driver.fault or f['fault'], driver.ready(now), f['imu_valid'],
                                    f['sensor_kind'], f['obstacle_detected'], f['obstacle_valid']))
        if not enabled and now > 0.3 and driver.ready(now):
            driver.arm(True, now)
            ctrl.enable(True, now)
            enabled = True
        if now >= next_image:
            next_image = now+1/15
            l = peer.lane(now, ctrl.expected_target(), ctrl.target_index)
            l.x, l.y, l.yaw = odom.x, odom.y, odom.yaw
            if disturbance and now > 2:
                import math
                l.lateral += 0.004*math.sin(now*5)
                l.heading += 0.005*math.sin(now*3)
            if injection == 'tape_end' and peer.x > c.task_length-1.2:  # camera ~1 m ahead runs off the tape
                l.valid = l.metric_valid = False
            if injection == 'blip' and 3 < now < 3.07:  # exactly one bad frame
                l.valid = l.metric_valid = False
            if injection == 'tape_gap' and c.task_length-1.2 < peer.x < c.task_length-0.8:
                l.valid = l.metric_valid = False
            if injection in ('short_gap', 'long_gap') and 0.8 < peer.x < (0.95 if injection == 'short_gap' else 1.4):
                l.valid = l.metric_valid = False
            if injection == 'vision_loss' and now > 3:
                l.valid = l.metric_valid = False
            ctrl.set_lane(l)
        if step % 5 != 0:
            continue
        cmd = ctrl.tick(now)
        driver.set_command(cmd.v, cmd.w, now)
        if cmd.state != last_state:
            transitions.append(dict(time_s=round(now, 3), x_m=round(peer.x, 3),
                                    y_m=round(peer.y, 3), state=cmd.state, reason=cmd.reason))
            last_state = cmd.state
        if cmd.state == 'FOLLOW':
            max_follow_error = max(max_follow_error, abs(peer.y-ctrl.target_index*0.4))
        if task == 2:
            import math
            for ox, oy in peer.obstacles:
                # Point-centre clearance only: not footprint/collision certification.
                minimum_obstacle_clearance = min(minimum_obstacle_clearance, math.hypot(peer.x-ox, peer.y-oy))
        rows.append(dict(time_s=round(now, 3), x_m=peer.x, y_m=peer.y, yaw_rad=peer.yaw,
                         v_mps=cmd.v, w_radps=cmd.w, state=cmd.state,
                         world_true_front_distance_m=peer.distance(), changes=ctrl.changes))
        if enabled and cmd.state in ('FAULT', 'COMPLETE'):
            break
    result = dict(task=task, state=ctrl.state, reason=ctrl.reason, lane_changes=ctrl.changes,
                  elapsed_s=now, final_x_m=peer.x, final_y_m=peer.y,
                  maximum_follow_center_error_m=max_follow_error,
                  minimum_point_center_obstacle_distance_m=minimum_obstacle_clearance if task==2 else None,
                  injection=injection, noisy_observations=disturbance,
                  evidence='Software peer with synthetic lane observations; no ROS, camera, physical motors or Gazebo tested.',
                  transitions=transitions)
    driver.close(now)
    if out:
        out = Path(out); out.mkdir(parents=True, exist_ok=True)
        (out/f'task{task}_summary.json').write_text(json.dumps(result, indent=2)+'\n')
        with (out/f'task{task}_trace.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    return result


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', default=str(ROOT/'validation/offline'))
    args = p.parse_args()
    results = [run(task, args.out) for task in (1, 2)]
    print(json.dumps(results, indent=2))
    sys.exit(0 if all(r['state']=='COMPLETE' for r in results) else 1)
