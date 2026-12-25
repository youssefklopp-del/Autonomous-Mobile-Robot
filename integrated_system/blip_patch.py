#!/usr/bin/env python3
"""While FOLLOWing, one bad camera frame no longer faults the run: the controller keeps steering on the last good
lane until it is older than observation_timeout (0.6 s on hardware), and only then faults (or starts FINISH).
Run from AMR_Integrated_System after blind_finish_patch.py. Backs up changed files (.before_blip). Safe to run twice."""
import shutil
from pathlib import Path

def patch(path, edits):
    p = Path(path); s = p.read_text()
    if 'blip' in s: print('already patched:', path); return
    shutil.copy(p, str(p) + '.before_blip')
    for old, new in edits:
        assert s.count(old) == 1, f'{path}: expected text not found once: {old[:60]!r}'
        s = s.replace(old, new)
    p.write_text(s); print('patched:', path)

patch('ros2_ws/src/amr_system/amr_system/control.py', [
    ("        previous_time = self.lane.time if self.lane else -math.inf\n        self.lane = lane\n",
     "        previous_time = self.lane.time if self.lane else -math.inf\n"
     "        if self.state == 'FOLLOW' and not self.lane_ok(lane) and self.lane_ok(self.lane):\n"
     "            return  # a blip: keep the last good lane; tick() still faults once it is older than observation_timeout\n"
     "        self.lane = lane\n"),
])
patch('tools/offline_demo.py', [
    ("            if injection == 'vision_loss' and now > 3:\n",
     "            if injection == 'blip' and 3 < now < 3.07:  # exactly one bad frame\n"
     "                l.valid = l.metric_valid = False\n"
     "            if injection == 'vision_loss' and now > 3:\n"),
])
patch('tests/test_system.py', [
    ("    def test_noisy_observations(self):\n",
     "    def test_one_bad_frame_does_not_fault(self):\n"
     "        r = run(1, injection='blip')\n"
     "        self.assertEqual(r['state'], 'COMPLETE', r)\n\n"
     "    def test_noisy_observations(self):\n"),
])
