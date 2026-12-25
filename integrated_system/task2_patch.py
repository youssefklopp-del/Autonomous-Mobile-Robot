#!/usr/bin/env python3
"""Pi side for the ultrasonic firmware + Task 2. Run from AMR_Integrated_System after blind_finish_patch.py and
blip_patch.py:   python3 task2_patch.py <front_sensor_x in metres: wheel axle -> sensor face>
1. FINISH goes back to camera FOLLOW once the lane is seen well again (4 good frames).
2. Both hardware tasks: obstacle_sensor 'range' (HC-SR04), speed 0.15 m/s.
   Task 1 stops if anything is closer than 0.35 m; Task 2 changes lane at 1.10 m.
3. Task 2 gets everything tuned for Task 1 (calibration, timeouts, camera, geometry, verified flags).
4. auto_cal.py also moves the Task 2 vision band. Backs up everything it changes (.before_t2)."""
import json, shutil, sys
from pathlib import Path
sys.path.insert(0, 'ros2_ws/src/amr_system')

def patch(path, marker, edits):
    p = Path(path); s = p.read_text()
    if marker in s: print('already patched:', path); return
    shutil.copy(p, str(p) + '.before_t2')
    for old, new in edits:
        assert s.count(old) == 1, f'{path}: expected text not found once: {old[:60]!r}'
        s = s.replace(old, new)
    p.write_text(s); print('patched:', path)

patch('ros2_ws/src/amr_system/amr_system/control.py', 'back_to_camera', [
    ("        if (self.state == 'FOLLOW' and not lane_fresh and c.blind_finish > 0\n",
     "        if self.state == 'FINISH' and lane_fresh and self.good_frames >= c.frames_required:\n"
     "            self.state = 'FOLLOW'  # back_to_camera: the lane is seen well again, steer on it\n"
     "        if (self.state == 'FOLLOW' and not lane_fresh and c.blind_finish > 0\n"),
])
patch('tools/offline_demo.py', 'tape_gap', [
    ("            if injection == 'vision_loss' and now > 3:\n",
     "            if injection == 'tape_gap' and c.task_length-1.2 < peer.x < c.task_length-0.8:\n"
     "                l.valid = l.metric_valid = False\n"
     "            if injection == 'vision_loss' and now > 3:\n"),
])
patch('tests/test_system.py', 'tape_gap', [
    ("    def test_noisy_observations(self):\n",
     "    def test_finish_returns_to_camera_after_tape_gap(self):\n"
     "        r = run(1, injection='tape_gap', blind_finish=1.3)\n"
     "        self.assertEqual(r['state'], 'COMPLETE', r)\n"
     "        self.assertEqual([t['state'] for t in r['transitions']][-3:], ['FINISH', 'FOLLOW', 'COMPLETE'])\n\n"
     "    def test_noisy_observations(self):\n"),
])
patch('auto_cal.py', 'task2.json', [
    ("    v.update(roi_top=round(top, 3), roi_bottom=round(bot, 3)); VCFG.write_text(json.dumps(v, indent=2))\n",
     "    v.update(roi_top=round(top, 3), roi_bottom=round(bot, 3)); VCFG.write_text(json.dumps(v, indent=2))\n"
     "    v2f = I / 'vision.hardware.task2.json'                                 # same camera, same band for Task 2\n"
     "    v2 = json.loads(v2f.read_text()); v2.update(roi_top=v['roi_top'], roi_bottom=v['roi_bottom']); v2f.write_text(json.dumps(v2, indent=2))\n"),
])

if len(sys.argv) != 2: sys.exit('give front_sensor_x, e.g.  python3 task2_patch.py 0.21')
FSX = float(sys.argv[1]); assert 0.0 <= FSX <= 0.4, 'front_sensor_x is metres from the wheel axle, 0 - 0.4'
from amr_system.control import Config
I = Path('integration')
def load(n): return json.loads((I / n).read_text())
def save(n, d): shutil.copy(I / n, I / (n + '.before_t2')); (I / n).write_text(json.dumps(d, indent=2))
s1, s2, v1, v2 = (load(n) for n in ('system.hardware.task1.json', 'system.hardware.task2.json',
                                    'vision.hardware.task1.json', 'vision.hardware.task2.json'))
s1['controller'].update(speed=0.15, obstacle_sensor='range', obstacle_trigger=0.35, front_sensor_x=FSX)
TASK_ONLY = {'task', 'task_length', 'blind_finish', 'obstacle_trigger', 'obstacle_sensor', 'front_sensor_x'}
s2['controller'].update({k: v for k, v in s1['controller'].items() if k not in TASK_ONLY})
s2['controller'].update(task=2, task_length=10.0, blind_finish=1.3, obstacle_sensor='range', obstacle_trigger=1.10,
                        front_sensor_x=FSX)
for k in ('geometry', 'camera', 'driver'): s2[k] = s1[k]
v2 = dict(v1, target_lane='right')
for s in (s1, s2): Config(**s['controller']).validate()
save('system.hardware.task1.json', s1); save('system.hardware.task2.json', s2); save('vision.hardware.task2.json', v2)
for n, s in (('task1', s1), ('task2', s2)):
    c = s['controller']
    print(f"{n}: speed {c['speed']} | sensor {c['obstacle_sensor']} trigger {c['obstacle_trigger']} m | "
          f"length {c['task_length']} m, blind {c.get('blind_finish')} m | front_sensor_x {c['front_sensor_x']}")
