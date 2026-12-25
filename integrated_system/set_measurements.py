#!/usr/bin/env python3
"""Writes the measured robot values into integration/system.hardware.task1.json and task2.json.
Run from the AMR_Integrated_System folder:  python3 set_measurements.py [serial port]
Makes a .bak copy of each file first, then checks the result with the team's own Config.validate().
"""
import glob, json, shutil, sys
sys.path.insert(0, 'ros2_ws/src/amr_system')
from amr_system.control import Config

GEOMETRY = dict(wheel_radius_m=0.0425, track_width_m=0.20, ticks_per_revolution=1553)   # measured, = ESP firmware
BODY = dict(robot_width=0.24, robot_length=0.28, base_to_front=0.21, base_to_rear=0.07)  # measured 2026-12-21
# shortcut: no obstacle sensor yet (ESP NO_IR_TEST). Task 1 never uses these two; Task 2 keeps null until measured.
TASK1_NO_SENSOR = dict(ir_min_detection_m=0.30, front_sensor_x=0.21)

port = sys.argv[1] if len(sys.argv) > 1 else (sorted(glob.glob('/dev/serial/by-id/*')) or [None])[0]
for task in (1, 2):
    f = f'integration/system.hardware.task{task}.json'
    shutil.copy(f, f + '.bak')
    d = json.load(open(f))
    d['geometry'].update(GEOMETRY)
    d['controller'].update(BODY)
    if task == 1:
        d['controller'].update(TASK1_NO_SENSOR)
    d['driver']['baudrate'] = 460800
    if port:
        d['driver']['port'] = port
    json.dump(d, open(f, 'w'), indent=2)
    try:
        Config(**d['controller']).validate()
        print(f'OK    {f}  port={d["driver"]["port"]}')
    except (TypeError, ValueError) as e:
        print(f'CHECK {f}: {e}')
