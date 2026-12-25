#!/usr/bin/env python3
"""Probe the proposed USB protocol using DISABLED ZERO commands only.

Firmware must already implement docs/ESP_PROTOCOL.md. This is not a
universal detector for arbitrary existing ESP serial protocols.
"""
import argparse
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/amr_system'))
from amr_system.driver import Driver, SerialTransport


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', required=True)
    p.add_argument('--baud', type=int, default=115200)
    p.add_argument('--seconds', type=float, default=10)
    p.add_argument('--out', default='validation/esp_probe.jsonl')
    a = p.parse_args()
    if not 0 < a.seconds <= 60:
        p.error('--seconds must be in (0,60]')
    start = time.monotonic()
    d = Driver(SerialTransport(a.port, a.baud), physical=True, verified=False, now=start)
    out = Path(a.out); out.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    try:
        with out.open('w') as log:
            while time.monotonic()-start < a.seconds:
                now = time.monotonic()
                for f in d.tick(now):
                    log.write(json.dumps(dict(host_elapsed_s=now-start, **f), allow_nan=False)+'\n')
                    count += 1
                time.sleep(.02)
    finally:
        d.close(time.monotonic())
    print(json.dumps(dict(feedback_samples=count, link_ready=d.ready(time.monotonic()),
                          fault=d.fault, bad_frames=d.bad_frames, output=str(out))))
    return 0 if count >= 20 and not d.fault else 1


if __name__ == '__main__':
    raise SystemExit(main())
