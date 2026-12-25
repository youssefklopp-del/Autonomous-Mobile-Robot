"""Task 1 diagnostic only. Motor supply must remain physically disconnected."""
import sys,json,time
from pathlib import Path
base=Path('integration')
s=json.loads((base/'system.hardware.task1.json').read_text())
vpath=base/s['vision_config']
v=json.loads(vpath.read_text())
print('MOTION BLOCKED. No enable or motion commands.')
print('Verification:',{k:x for k,x in s['controller'].items() if k.endswith('_verified')})
for k in ('mount_id','threshold','lookahead_m','lane_width_m'):
    print(k,v.get(k))
for k in ('intrinsics_file','ground_file'):
    p=vpath.parent/v.get(k,'')
    print(k,p,'present (not validated)' if p.is_file() else 'MISSING')
print('Independent emergency stop and real obstacle sensing NOT verified.')
if '--usb' not in sys.argv:sys.exit(0)
if input('Motor battery physically disconnected? Type OFF to continue: ').strip()!='OFF':sys.exit('Cancelled')
sys.path.insert(0,str(Path('ros2_ws/src/amr_system').resolve()))
from amr_system.driver import Driver,SerialTransport
from amr_system.protocol import decode
class ZeroOnly(SerialTransport):
    def write(self,data):
        m=decode(data)
        if m.get('type')!='cmd' or m.get('enable') is not False or m.get('v_mps')!=0 or m.get('w_radps')!=0:
            raise RuntimeError('Blocked unexpected output')
        return super().write(data)
cfg=s['driver']
d=Driver(ZeroOnly(cfg['port'],cfg['baudrate']),physical=True,verified=False,now=time.monotonic())
rows=[]
try:
    end=time.monotonic()+10
    while time.monotonic()<end:
        rows.extend(d.tick(time.monotonic()))
        if d.fault:break
        time.sleep(.02)
finally:d.close(time.monotonic())
print('Samples',len(rows),'bad frames',d.bad_frames,'fault',repr(d.fault))
if rows:
    for key in ('imu_valid','obstacle_valid','obstacle_detected','estop','fault'):
        print(key,{r[key] for r in rows})
    print('Reported obstacle validity does not prove a sensor is installed.')
print('END: KEEP MOTOR POWER OFF.')
