"""Driver link/session watchdog; transport injected for testing or serial I/O."""
from collections import OrderedDict
import math
import uuid
from .protocol import encode, decode, feedback, Framer


class Driver:
    def __init__(self, transport, physical=False, verified=False, now=0.0,
                 command_timeout=0.20, feedback_timeout=0.25, max_v=0.25, max_w=1.0):
        self.transport = transport
        self.physical = physical
        self.verified = verified
        self.session = uuid.uuid4().hex
        self.seq = 0
        self.pending = OrderedDict()
        self.last_ack = -1
        self.last_feedback_seq = -1
        self.last_feedback = self.last_ack_time = -math.inf
        self.last_uptime_ms = -1
        self.last_sample_ms = -1
        self.boot_id = None
        self.telemetry = None
        self.parser = Framer()
        self.fault = ''
        self.started = now
        self.armed = False
        self.command = (0.0, 0.0, -math.inf)
        self.command_timeout = command_timeout
        self.feedback_timeout = feedback_timeout
        self.max_v, self.max_w = max_v, max_w
        self.bad_frames = 0

    def ready(self, now):
        return (not self.fault and self.telemetry is not None
                and 0 <= now-self.last_feedback <= self.feedback_timeout
                and 0 <= now-self.last_ack_time <= self.feedback_timeout
                and not self.telemetry['estop'] and not self.telemetry['fault']
                and self.telemetry['imu_valid']
                and (self.telemetry['range_valid'] if self.telemetry['sensor_kind']=='range' else self.telemetry['obstacle_valid']))

    def arm(self, value, now):
        # Faults require process restart after diagnosing, not an automatic retry.
        self.armed = bool(value and self.ready(now) and (not self.physical or self.verified))
        self.command = (0.0, 0.0, now)
        return self.armed

    def set_command(self, v, w, now):
        if not all(math.isfinite(x) for x in (v, w, now)) or abs(v) > self.max_v or abs(w) > self.max_w or v < 0:
            self.fault = 'invalid_command'
            self.armed = False
            return
        self.command = (v, w, now)

    def tick(self, now):
        fresh = []
        try:
            data = self.transport.read()
            for raw in self.parser.feed(data):
                try:
                    f = feedback(decode(raw))
                except ValueError:
                    self.bad_frames += 1
                    continue
                if f['session'] != self.session:
                    continue
                if self.boot_id is not None and f['boot_id'] != self.boot_id:
                    self.fault = 'esp_reboot'
                    self.armed = False
                    continue
                if (f['seq'] <= self.last_feedback_seq or f['uptime_ms'] <= self.last_uptime_ms
                        or f['sample_ms'] <= self.last_sample_ms):
                    continue
                # The acknowledged frame must have been sent recently in this session.
                sent_at = self.pending.get(f['ack'])
                if sent_at is None or not 0 <= now-sent_at <= self.feedback_timeout:
                    continue
                self.boot_id = f['boot_id']
                self.last_feedback_seq = f['seq']
                self.last_uptime_ms = f['uptime_ms']
                self.last_sample_ms = f['sample_ms']
                self.last_feedback = now
                if f['ack'] > self.last_ack:
                    self.last_ack = f['ack']
                    self.last_ack_time = now
                self.telemetry = f
                fresh.append(f)
            if self.armed and not self.ready(now):
                self.fault = 'feedback_or_ack_timeout'
                self.armed = False
            v, w, timestamp = self.command
            enable = (self.armed and self.ready(now) and 0 <= now-timestamp <= self.command_timeout
                      and (not self.physical or self.verified))
            if self.armed and not 0 <= now-timestamp <= self.command_timeout:
                self.fault = 'command_timeout'
                self.armed = False
                enable = False
            if not enable:
                v = w = 0.0
            self.seq += 1
            packet = dict(v=1, type='cmd', session=self.session, seq=self.seq,
                          enable=enable, v_mps=v, w_radps=w,
                          ttl_ms=round(1000*self.command_timeout))
            raw = encode(packet)
            written = self.transport.write(raw)
            if written != len(raw):
                raise OSError('Partial serial write')
            self.pending[self.seq] = now
            while len(self.pending) > 128:
                self.pending.popitem(last=False)
        except (OSError, ValueError) as error:
            self.fault = 'transport_error:'+str(error)
            self.armed = False
        return fresh

    def close(self, now):
        self.armed = False
        self.command = (0.0, 0.0, now)
        try:
            self.tick(now)
        finally:
            self.transport.close()


class SerialTransport:
    def __init__(self, port, baudrate=115200):
        import serial
        # A bounded write prevents a stalled serial port monopolizing the executor.
        self.port = serial.Serial(port=port, baudrate=baudrate, timeout=0,
                                  write_timeout=0.03, exclusive=True)

    def read(self):
        return self.port.read(min(4096, self.port.in_waiting))

    def write(self, data):
        return self.port.write(data)

    def close(self):
        self.port.close()
