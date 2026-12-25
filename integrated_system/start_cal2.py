#!/usr/bin/env python3
"""start_cal: car placed centred + straight at the start of the right lane, launch running.
Grabs frames, re-fits camera pitch (tapes must be parallel, 0.40 m apart), moves the ROI to 0.85-1.15 m ahead,
measures the camera lateral/heading offset and writes them. Then restart the launch."""
import sys, json, math, shutil, time, statistics as st, cv2 as cv, numpy as np, rclpy
from dataclasses import replace
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
sys.path.insert(0, 'ros2_ws/src/amr_vision')
from amr_vision.geometry import transform, build_mapping
from amr_vision.core import Settings, Pipeline, segment
TASK = sys.argv[1] if len(sys.argv) > 1 else '2'
VC = f'integration/vision.hardware.task{TASK}.json'; SC = f'integration/system.hardware.task{TASK}.json'; GP = 'integration/calibration/ground.json'
K = np.asarray(json.load(open('integration/calibration/intrinsics.json'))['camera_matrix'], float); Ki = np.linalg.inv(K)
def R(d): c, s = math.cos(d), math.sin(d); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
rclpy.init(); n = rclpy.create_node('start_cal'); br = CvBridge(); got = []
n.create_subscription(Image, '/camera/image_raw', lambda m: got.append(br.imgmsg_to_cv2(m, 'bgr8')), qos_profile_sensor_data)
t = time.time()
while len(got) < 12 and time.time() - t < 15: rclpy.spin_once(n, timeout_sec=0.1)
if len(got) < 6: sys.exit('no camera frames (is the launch running?)')
frames = got[2:]
def pitch_of(frame, base, H):
    u = Pipeline(base).preprocess(frame)
    s = replace(base, roi_top=0.16, roi_bottom=0.31, rows=40)
    b, _, ys, _, _ = segment(u, s); rows = np.arange(min(ys), max(ys)+1, 3.0); best = None
    for i in range(len(b)):
        for j in range(i+1, len(b)):
            for deg in np.arange(-25, 25, 0.1):
                try:
                    Hn = H@K@R(math.radians(deg))@Ki
                    a, c = [np.polyfit(*transform(Hn, np.column_stack([np.polyval(x[0], rows), rows])).T, 1) for x in (b[i], b[j])]
                except Exception: continue
                if abs(a[0]-c[0]) < 0.004:
                    w = np.polyval(a, 1)-np.polyval(c, 1); sc = abs(w-base.lane_width_m)
                    if sc < 0.05 and (best is None or sc < best[0]): best = (sc, deg, w)
    return best
for it in range(4):
    base = Settings.from_file(VC); H = Pipeline(base).ground.h
    res = [p for p in (pitch_of(f, base, H) for f in frames[:5]) if p]
    if not res: sys.exit('could not see two parallel tapes 0.40 m apart: place the car centred in the right lane, nobody on the track')
    d = st.median([r[1] for r in res]); wmed = st.median([r[2] for r in res]); print(f'pass {it}: pitch correction {d:+.2f} deg, width {st.median([r[2] for r in res]):.3f} m ({len(res)}/5 frames)')
    if abs(d) < 0.1 and abs(wmed-base.lane_width_m) < 0.005: break
    k = base.lane_width_m/wmed  # auto_scale: camera height moved -> the lane reads wider/narrower; scale the ground
    Hn = np.diag([k, k, 1.0])@H@K@R(math.radians(d if abs(d) >= 0.1 else 0.0))@Ki
    g = json.load(open(GP)); shutil.copy(GP, GP+'.prev')
    # new correspondences sampled inside the image (rotating the old points can push them off the image)
    Hinv = np.linalg.inv(Hn); rowof = lambda x: (lambda q: q[1]/q[2])(Hinv@np.array([x, 0, 1.0]))
    r_far, r_near = max(5.0, rowof(1.6)), min(470.0, rowof(0.6))
    ip = [[1., r_far], [638., r_far], [1., r_near], [638., r_near], [200., (r_far+r_near)/2], [440., (r_far+r_near)/2]]
    vp = [[320., (r_far+r_near)/2-5], [260., (2*r_near+r_far)/3]]
    g['image_points_px'] = [[round(a, 2), round(b, 2)] for a, b in ip]; g['validation_image_px'] = [[round(a, 2), round(b, 2)] for a, b in vp]
    g['ground_points_m'] = transform(Hn, np.array(g['image_points_px'])).round(5).tolist()
    g['validation_ground_m'] = transform(Hn, np.array(g['validation_image_px'])).round(5).tolist()
    chk = build_mapping(dict(g)); g['homography'] = chk['homography']; g['mapping_id'] = chk['mapping_id']; json.dump(g, open(GP, 'w'), indent=2)
    Hi = np.linalg.inv(np.asarray(chk['homography'], float))
    row = lambda x: (lambda q: q[1]/q[2])(Hi@np.array([x, 0, 1.0]))
    top, bot = row(0.95)/480, row(0.65)/480
    if bot-top < 34/480: m = (top+bot)/2; top, bot = m-17/480, m+17/480
    v = json.load(open(VC)); shutil.copy(VC, VC+'.prev'); v.update(roi_top=round(top, 3), roi_bottom=round(bot, 3)); json.dump(v, open(VC, 'w'), indent=2)
    rr = (top+0.35*(bot-top))*480; qq = np.asarray(chk['homography'], float)@np.array([320, rr, 1.0])
    sc = json.load(open(SC)); sc['controller']['lane_end_offset'] = round(float(qq[0]/qq[2]), 3); json.dump(sc, open(SC, 'w'), indent=2)
    print(f'  ROI -> {v["roi_top"]} .. {v["roi_bottom"]}  scale x{k:.3f}  lane_end {sc["controller"]["lane_end_offset"]}')
p = Pipeline(Settings.from_file(VC)); lat = []; hd = []
for i, f in enumerate(frames):
    r, _, _ = p.process(f, i+1, i+1)
    if r['control_ready']: lat.append(r['lateral_error_m']); hd.append(r['heading_error_rad'])
print(f'lane seen in {len(lat)}/{len(frames)} frames')
if len(lat) < len(frames)//2: sys.exit('lane not seen reliably: check that nobody/nothing dark is near the start')
s = json.load(open(SC)); shutil.copy(SC, SC+'.prev')
s['camera'].update(lateral_offset_m=round(st.median(lat), 4), heading_offset_rad=round(st.median(hd), 4)); json.dump(s, open(SC, 'w'), indent=2)
print('camera offsets ->', s['camera']['lateral_offset_m'], s['camera']['heading_offset_rad'], ' (restart the launch to apply)')
