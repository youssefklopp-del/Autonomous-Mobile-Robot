#!/usr/bin/env python3
"""Read-only: why is no lane seen? Tries detection modes on live frames, saves calibration/why.png. Launch must run."""
import sys
from collections import Counter
from dataclasses import replace
src = open('auto_cal.py').read(); exec(src.split("if __name__")[0])
print('auto_cal reads:', [l.strip() for l in src.splitlines() if 'dark =' in l or 'BLACKHAT' in l])
base = Settings.from_file(VCFG)
print('config:', base.threshold_mode, base.threshold, 'ROI', base.roi_top, base.roi_bottom)
frames = [cv.imread(sys.argv[1])] if len(sys.argv) > 1 else ros_frames()
tries = [(base.threshold_mode, base.threshold)] + [('blackhat', t) for t in (8, 12, 20, 30, 40)] + [('manual', t) for t in (75, 100, 130)]
for mode, th in tries:
    p = Pipeline(replace(base, threshold_mode=mode, threshold=th)); c = Counter(); ready = 0
    for i, f in enumerate(frames):
        r, over, mask = p.process(f, i + 1, i + 1); ready += bool(r['control_ready'])
        c[f"{r['reason']}/{r['metric_reason']}/lines={r['boundary_count']}"] += 1
    if (mode, th) == tries[0]: first = np.hstack([over, cv.cvtColor(mask, cv.COLOR_GRAY2BGR)])
    print(f'{mode:8} {th:3} ready {ready}/{len(frames)}', dict(c))
cv.imwrite('calibration/why.png', first); print('saved calibration/why.png')
