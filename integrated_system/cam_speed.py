#!/usr/bin/env python3
"""Run with the launch STOPPED (it needs /dev/video0). Measures how fast the camera really delivers frames
for a few fps/format settings, and how long the team's vision takes per frame. Prints a short table."""
import sys, time, numpy as np, cv2 as cv
sys.path.insert(0, 'ros2_ws/src/amr_vision')
from amr_vision.core import Pipeline, Settings

def grab(fps, fourcc, secs=3.0):
    c = cv.VideoCapture('/dev/video0', cv.CAP_V4L2)
    if fourcc: c.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*fourcc))
    c.set(cv.CAP_PROP_FRAME_WIDTH, 640); c.set(cv.CAP_PROP_FRAME_HEIGHT, 480)
    c.set(cv.CAP_PROP_FPS, fps); c.set(cv.CAP_PROP_BUFFERSIZE, 1)
    for _ in range(5): c.read()                      # let exposure settle
    t, gaps, frame = time.monotonic(), [], None
    end = t + secs
    while time.monotonic() < end:
        ok, frame = c.read(); now = time.monotonic()
        if not ok: break
        gaps.append(now - t); t = now
    c.release()
    g = np.array(gaps) * 1000
    print(f'camera fps={fps:<4} fourcc={fourcc or "default":7} -> {len(g)/secs:5.1f} frames/s  gap median {np.median(g):4.0f} ms  max {g.max():4.0f} ms')
    return frame

frame = None
for fps, fcc in ((10, ''), (15, ''), (30, ''), (15, 'MJPG'), (30, 'MJPG')):
    try:
        f = grab(fps, fcc); frame = f if f is not None else frame
    except Exception as e: print("camera", fps, fcc, "failed:", e)
assert frame is not None, "no frame from /dev/video0 (is the launch still running?)"
p = Pipeline(Settings.from_file('integration/vision.hardware.task1.json'))
ts = []
for i in range(30):
    t = time.monotonic(); r = p.process(frame, 1, 1)[0]; ts.append((time.monotonic() - t) * 1000)
print(f'vision per frame: median {np.median(ts):.0f} ms  max {max(ts):.0f} ms | last result valid={r["valid"]} metric={r.get("metric_reason")}')
