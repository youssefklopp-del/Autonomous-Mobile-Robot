"""AMR serial protocol v1: canonical JSON, TAB, CRC32 hex, LF.

CRC covers only the exact JSON UTF-8 bytes. No raw unframed motor commands.
Firmware must implement this contract or an adapter must be written.
"""
import json
import math
import zlib

MAX_FRAME = 1024


def encode(value):
    body = json.dumps(value, separators=(',', ':'), sort_keys=True, allow_nan=False).encode('utf-8')
    frame = body+b'\t'+f'{zlib.crc32(body):08x}'.encode()+b'\n'
    if len(frame) > MAX_FRAME:
        raise ValueError('Frame too long')
    return frame


def decode(frame):
    if len(frame) > MAX_FRAME or not frame.endswith(b'\n'):
        raise ValueError('Missing newline/oversized frame')
    try:
        body, crc = frame[:-1].rsplit(b'\t', 1)
        if len(crc) != 8 or int(crc, 16) != zlib.crc32(body):
            raise ValueError('CRC mismatch')
        def pairs(items):
            d = {}
            for k, v in items:
                if k in d:
                    raise ValueError('Duplicate key')
                d[k] = v
            return d
        value = json.loads(body, object_pairs_hook=pairs,
                           parse_constant=lambda _: (_ for _ in ()).throw(ValueError('Nonfinite JSON')))
    except (UnicodeError, json.JSONDecodeError) as error:
        raise ValueError('Invalid JSON') from error
    if not isinstance(value, dict) or type(value.get('v')) is not int or value['v'] != 1:
        raise ValueError('Unsupported protocol version')
    return value


def integer(value, name, low=0, high=2**63-1):
    if type(value) is not int or not low <= value <= high:
        raise ValueError('Invalid integer: '+name)
    return value


def number(value, name, lo=-math.inf, hi=math.inf):
    if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
        raise ValueError('Invalid number: '+name)
    return float(value)


def feedback(value):
    if value.get('type') != 'feedback':
        raise ValueError('Expected feedback')
    for key in ('boot_id', 'session', 'fault'):
        if not isinstance(value.get(key), str) or len(value[key]) > 100:
            raise ValueError('Invalid string: '+key)
    if not value['boot_id'] or not value['session']:
        raise ValueError('Missing boot/session identifier')
    for key in ('seq', 'ack', 'uptime_ms', 'sample_ms'):
        integer(value.get(key), key)
    if not 0 <= value['uptime_ms']-value['sample_ms'] <= 100:
        raise ValueError('Stale or future sensor sample')
    for key in ('left_ticks', 'right_ticks'):
        integer(value.get(key), key, -(2**63), 2**63-1)
    number(value.get('gyro_z_radps'), 'gyro_z_radps', -20, 20)
    if value.get('sensor_kind') not in ('ir', 'range'):
        raise ValueError('Invalid sensor_kind')
    if value['sensor_kind'] == 'range':
        number(value.get('front_m'), 'front_m', 0.0, 20.0)
    elif value.get('front_m') is not None or value.get('range_valid') is not False:
        raise ValueError('Digital IR cannot claim a distance reading')
    for key in ('range_valid', 'imu_valid', 'estop', 'obstacle_detected', 'obstacle_valid'):
        if type(value.get(key)) is not bool:
            raise ValueError('Invalid bool: '+key)
    return value


class Framer:
    """Bounded stream parser; drop an overlong line in full, never parse its tail."""
    def __init__(self):
        self.buffer = bytearray()
        self.dropping = False

    def feed(self, data):
        frames = []
        for b in data:
            if self.dropping:
                if b == 10:
                    self.dropping = False
                continue
            self.buffer.append(b)
            if len(self.buffer) > MAX_FRAME:
                self.buffer.clear()
                self.dropping = b != 10
            elif b == 10:
                frames.append(bytes(self.buffer))
                self.buffer.clear()
        return frames
