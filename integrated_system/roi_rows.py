#!/usr/bin/env python3
"""One camera frame: list the dark runs on each row of the vision band (to see why coverage is low) and save
the frame with the band drawn as calibration/roi_check.png."""
import json, sys, numpy as np, cv2 as cv
sys.path.insert(0, 'ros2_ws/src/amr_vision')
from amr_vision.core import Pipeline, Settings
sys.argv = ['x']; exec(open('auto_cal.py').read().split("if __name__")[0])
p = Pipeline(Settings.from_file(VCFG)); f = ros_frames(1)[0]; u = p.preprocess(f)
g = cv.cvtColor(u, cv.COLOR_BGR2GRAY); s = p.settings
top, bot = int(s.roi_top * 480), int(s.roi_bottom * 480)
for v in np.linspace(top, bot - 1, 12).astype(int):
    dark = np.flatnonzero(g[v] < s.threshold)
    segs = [(int(a.mean()), a.size) for a in np.split(dark, np.flatnonzero(np.diff(dark) > 1) + 1)] if dark.size else []
    print(f'row {v}: (centre,width) {segs}  darkest {int(g[v].min())}')
cv.rectangle(u, (0, top), (639, bot), (0, 0, 255), 1); cv.imwrite('calibration/roi_check.png', u)
print('saved calibration/roi_check.png | threshold', s.threshold, '| result', p.process(f, 1, 1)[0].get('confidence'))
