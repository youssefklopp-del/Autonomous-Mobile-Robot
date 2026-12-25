import sys, json, glob, cv2 as cv, numpy as np
from collections import Counter
from dataclasses import replace
sys.path.insert(0,'ros2_ws/src/amr_vision')
src=open('ros2_ws/src/amr_vision/amr_vision/core.py').read().replace('from .geometry','from amr_vision.geometry')
ns={'__name__':'cx'}; exec(compile(src,'core','exec'),ns)
run=sys.argv[1]; over=json.loads(sys.argv[2]) if len(sys.argv)>2 else {}
base=replace(ns['Settings'].from_file('integration/vision.hardware.task2.json'),**over)
log=[json.loads(l) for l in open(f"runs/{run}/log.jsonl")][80:425]
x0=log[0]['x'] or 0
p=ns['Pipeline'](base); rows=[]
for i,e in enumerate(log):
    f=cv.imread(f'runs/{run}/{e["f"]}'); r,_,_=p.process(f,i+1,i+1)
    rows.append((e,(e['x'] or 0)-x0,r))
seg=Counter(); bad=Counter()
for e,x,r in rows:
    k=int(x); seg[k]+=1
    if not r['control_ready']: bad[(k,r['reason'] if r['reason']!='ok' else r['metric_reason'])]+=1
tot=sum(1 for _,_,r in rows if r['control_ready'])
print(f'READY {tot}/{len(rows)}  settings {over}')
for k in sorted(seg):
    b={rr:c for (kk,rr),c in bad.items() if kk==k}
    print(f' {k:2d}-{k+1}m: {seg[k]-sum(b.values()):3d}/{seg[k]:3d}', b)
if '--range' in sys.argv:
    for e,x,r in rows:
        if e['rng'] is not None and e['rng']<3.9: print('rng x=%.2f %.2f'%(x,e['rng']))
if '--lat' in sys.argv:
    for e,x,r in rows[::5]: print('x=%.2f'%x, r['reason'], r['boundary_count'], r.get('lateral_error_m'), r.get('lane_width_m'))
