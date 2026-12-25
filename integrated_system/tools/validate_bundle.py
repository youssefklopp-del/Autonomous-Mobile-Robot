#!/usr/bin/env python3
"""Static source/config/package checks. This does not import ROS or OpenCV."""
import ast
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/amr_system'))
from amr_system.control import Config
from amr_system.odometry import Geometry


def main():
    count = 0
    for p in ROOT.rglob('*.py'):
        if '__pycache__' in p.parts:
            continue
        ast.parse(p.read_text(encoding='utf-8-sig'), filename=str(p))
        count += 1
    packages = set()
    for p in (ROOT/'ros2_ws/src').glob('*/package.xml'):
        tree = ET.parse(p).getroot()
        packages.add(tree.findtext('name'))
    assert packages == {'amr_vision', 'amr_vision_msgs', 'amr_system', 'amr_robot_msgs'}, packages
    for p in ROOT.rglob('*.json'):
        json.loads(p.read_text(encoding='utf-8-sig'))
    for p in (ROOT/'integration').glob('system.*.json'):
        v = json.loads(p.read_text())
        if v['mode'] == 'hardware':
            # A shipped physical template must fail closed until measured.
            pending = any(x is None for x in [*v['controller'].values(),*v['geometry'].values()])
            if pending:
                assert v['controller']['hardware_verified'] is False
                assert v['controller']['sensors_verified'] is False
                assert v['controller']['track_verified'] is False
            else:
                Config(**v['controller']).validate()
                Geometry(**v['geometry']).validate()
        else:
            Config(**v['controller']).validate()
            Geometry(**v['geometry']).validate()
        assert (p.parent/v['vision_config']).is_file()
    assert (ROOT/'ros2_ws/src/amr_system/amr_system/camera_source.py').read_bytes() == (ROOT/'camera_bridge.py').read_bytes()
    print(f'PASS: {count} Python sources parse, four ROS packages, JSON profiles, measured-only hardware templates, camera copy consistency.')


if __name__ == '__main__':
    main()
