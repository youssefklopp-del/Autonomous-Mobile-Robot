#!/usr/bin/env python3
"""Encode/decode one v1 packet on stdin. No serial access."""
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'ros2_ws/src/amr_system'))
from amr_system.protocol import encode, decode

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('operation', choices=('encode', 'decode'))
a = p.parse_args()
if a.operation == 'encode':
    sys.stdout.buffer.write(encode(json.load(sys.stdin)))
else:
    print(json.dumps(decode(sys.stdin.buffer.readline()), indent=2, allow_nan=False))
