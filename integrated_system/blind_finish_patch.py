#!/usr/bin/env python3
"""Add a 'blind finish' to the team controller: when the lane is lost within the last `blind_finish` metres
(the camera looks ~1 m ahead, so it sees the tape end before the robot gets there), keep driving straight on the
road line using wheel odometry + gyro until task_length, then COMPLETE. blind_finish=0 keeps the old behaviour.
Usage: python3 blind_finish_patch.py [metres, default 1.3]. Run from AMR_Integrated_System. Backs up every file it changes (.before_blind). Safe to run twice."""
import json, shutil, sys
from pathlib import Path

def patch(path, edits):
    p = Path(path); s = p.read_text()
    if 'blind_finish' in s: print('already patched:', path); return
    shutil.copy(p, str(p) + '.before_blind')
    for old, new in edits:
        assert s.count(old) == 1, f'{path}: expected text not found once: {old[:60]!r}'
        s = s.replace(old, new)
    p.write_text(s); print('patched:', path)

C = 'ros2_ws/src/amr_system/amr_system/control.py'
patch(C, [
    ("    task_length: float = 10.0\n",
     "    task_length: float = 10.0\n"
     "    # Metres before the finish where a lost lane (tape end seen by the forward camera) is allowed: the robot\n"
     "    # then holds the road line on odometry + gyro until task_length. 0 = off (any lost lane faults).\n"
     "    blind_finish: float = 0.0\n"),
    ("        if self.robot_width + 2*self.boundary_margin >= self.lane_width:\n",
     "        if not 0 <= self.blind_finish <= min(self.task_length, 2.0):\n"
     "            raise ValueError('blind_finish must be between 0 and min(task_length, 2.0) m')\n"
     "        if self.robot_width + 2*self.boundary_margin >= self.lane_width:\n"),
    ("        if self.state != 'CHANGE' and not lane_fresh:\n",
     "        if (self.state == 'FOLLOW' and not lane_fresh and c.blind_finish > 0\n"
     "                and x >= c.task_length-c.blind_finish):\n"
     "            self.state = 'FINISH'  # end of the visible track: finish the last metre(s) on odometry\n"
     "        if self.state not in ('CHANGE', 'FINISH') and not lane_fresh:\n"),
    ("        else:\n            l = self.lane\n            base_error",
     "        elif self.state == 'FINISH':\n"
     "            # Same road-frame tracking law as CHANGE, on a straight reference at the current lane centre.\n"
     "            v = c.speed\n"
     "            w = c.ky*(self.target_index*c.lane_width-y)-c.kh*heading-c.kr*s.gyro\n"
     "        else:\n            l = self.lane\n            base_error"),
])
patch('tools/offline_demo.py', [
    ("def run(task=1, out=None, disturbance=False, injection=None, obstacles=None):\n    c = Config(task=task)",
     "def run(task=1, out=None, disturbance=False, injection=None, obstacles=None, blind_finish=0.0):\n    c = Config(task=task, blind_finish=blind_finish)"),
    ("            if injection == 'vision_loss' and now > 3:\n",
     "            if injection == 'tape_end' and peer.x > c.task_length-1.2:  # camera ~1 m ahead runs off the tape\n"
     "                l.valid = l.metric_valid = False\n"
     "            if injection == 'vision_loss' and now > 3:\n"),
])
patch('tests/test_system.py', [
    ("    def test_noisy_observations(self):\n",
     "    def test_tape_end_faults_without_blind_finish(self):\n"
     "        r = run(1, injection='tape_end')\n"
     "        self.assertEqual(r['state'], 'FAULT', r)\n\n"
     "    def test_blind_finish_reaches_task_length(self):\n"
     "        r = run(1, injection='tape_end', blind_finish=1.3)\n"
     "        self.assertEqual(r['state'], 'COMPLETE', r)\n"
     "        self.assertIn('FINISH', [t['state'] for t in r['transitions']])\n"
     "        self.assertGreater(r['final_x_m'], 9.9)\n"
     "        self.assertLess(abs(r['final_y_m']), 0.05)\n\n"
     "    def test_lane_lost_before_blind_window_still_faults(self):\n"
     "        r = run(1, injection='vision_loss', blind_finish=1.3)\n"
     "        self.assertEqual(r['state'], 'FAULT', r)\n\n"
     "    def test_noisy_observations(self):\n"),
])
BLIND = float(sys.argv[1]) if len(sys.argv) > 1 else 1.3
f = Path('integration/system.hardware.task1.json')
if f.exists():
    s = json.loads(f.read_text())
    if s['controller'].get('blind_finish') != BLIND:
        shutil.copy(f, str(f) + '.before_blind')
        s['controller']['blind_finish'] = BLIND
        sys.path.insert(0, 'ros2_ws/src/amr_system')
        from amr_system.control import Config
        Config(**s['controller']).validate()
        f.write_text(json.dumps(s, indent=2))
    print('hardware task1: blind_finish', s['controller']['blind_finish'], '| task_length', s['controller']['task_length'])
