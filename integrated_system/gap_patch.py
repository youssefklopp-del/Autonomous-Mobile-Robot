#!/usr/bin/env python3
"""Bridge short tape defects: in FOLLOW, if the lane is lost, hold the road line on odometry + gyro (FINISH law)
for up to gap_bridge metres since the last good lane, then back to the camera; longer gaps still fault.
Run from AMR_Integrated_System after task2_patch.py:   python3 gap_patch.py   (backups: .before_gap)"""
import json, shutil, sys
from pathlib import Path
sys.path.insert(0, 'ros2_ws/src/amr_system')

def patch(path, marker, edits):
    p = Path(path); s = p.read_text()
    if marker in s: print('already patched:', path); return
    shutil.copy(p, str(p) + '.before_gap')
    for old, new in edits:
        assert s.count(old) == 1, f'{path}: expected text not found once: {old[:60]!r}'
        s = s.replace(old, new)
    p.write_text(s); print('patched:', path)

patch('ros2_ws/src/amr_system/amr_system/control.py', 'gap_bridge', [
    ("    blind_finish: float = 0.0\n",
     "    blind_finish: float = 0.0\n"
     "    # Metres a lost lane is bridged on odometry + gyro in FOLLOW (short tape defects). 0 = off.\n"
     "    gap_bridge: float = 0.0\n"),
    ("            raise ValueError('blind_finish must be between 0 and min(task_length, 2.0) m')\n",
     "            raise ValueError('blind_finish must be between 0 and min(task_length, 2.0) m')\n"
     "        if not 0 <= self.gap_bridge <= 0.5:\n"
     "            raise ValueError('gap_bridge must be between 0 and 0.5 m')\n"),
    ("        self.road = None\n", "        self.road = self.bridge_from = None\n"),
    ("        self.road = self.change = None\n", "        self.road = self.change = self.bridge_from = None\n"),
    ("        if (self.state == 'FOLLOW' and not lane_fresh and c.blind_finish > 0\n"
     "                and x >= c.task_length-c.blind_finish):\n"
     "            self.state = 'FINISH'  # end of the visible track: finish the last metre(s) on odometry\n",
     "        final_zone = c.blind_finish > 0 and x >= c.task_length-c.blind_finish\n"
     "        if self.state == 'FOLLOW' and not lane_fresh and (final_zone or c.gap_bridge > 0):\n"
     "            self.state = 'FINISH'  # tape end (final zone) or a short tape defect: hold the road line on odometry\n"
     "            self.bridge_from = None if final_zone else x\n"
     "        if self.state == 'FINISH' and self.bridge_from is not None:\n"
     "            if lane_fresh or final_zone:\n"
     "                self.bridge_from = None if final_zone else x  # gap measured from the last good lane\n"
     "            elif x-self.bridge_from > c.gap_bridge:\n"
     "                self.fail('lane_invalid_or_stale')\n"
     "                return self.stop(self.reason)\n"),
])
patch('tools/offline_demo.py', 'short_gap', [
    ("obstacles=None, blind_finish=0.0):\n    c = Config(task=task, blind_finish=blind_finish)\n",
     "obstacles=None, blind_finish=0.0, gap_bridge=0.0):\n    c = Config(task=task, blind_finish=blind_finish, gap_bridge=gap_bridge)\n"),
    ("            if injection == 'vision_loss' and now > 3:\n",
     "            if injection in ('short_gap', 'long_gap') and 0.8 < peer.x < (0.95 if injection == 'short_gap' else 1.4):\n"
     "                l.valid = l.metric_valid = False\n"
     "            if injection == 'vision_loss' and now > 3:\n"),
])
patch('tests/test_system.py', 'short_gap', [
    ("    def test_noisy_observations(self):\n",
     "    def test_short_tape_gap_is_bridged(self):\n"
     "        self.assertEqual(run(1, injection='short_gap')['state'], 'FAULT')\n"
     "        r = run(1, injection='short_gap', gap_bridge=0.25)\n"
     "        self.assertEqual(r['state'], 'COMPLETE', r)\n"
     "        self.assertIn('FINISH', [t['state'] for t in r['transitions']])\n\n"
     "    def test_long_tape_gap_still_faults(self):\n"
     "        r = run(1, injection='long_gap', gap_bridge=0.25)\n"
     "        self.assertEqual((r['state'], r['reason']), ('FAULT', 'lane_invalid_or_stale'), r)\n\n"
     "    def test_noisy_observations(self):\n"),
])

from amr_system.control import Config
for n in ('system.hardware.task1.json', 'system.hardware.task2.json'):
    f = Path('integration') / n; s = json.loads(f.read_text())
    if s['controller'].get('gap_bridge') != 0.25:
        shutil.copy(f, str(f) + '.before_gap')
        s['controller']['gap_bridge'] = 0.25
        Config(**s['controller']).validate(); f.write_text(json.dumps(s, indent=2))
    print(n, '| gap_bridge', s['controller']['gap_bridge'])
