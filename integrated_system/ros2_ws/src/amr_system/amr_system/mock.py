"""Software-only ESP peer and planar world. Not Gazebo/course simulation evidence."""
import math
from .protocol import decode, encode
from .odometry import wheels
from .control import Lane, wrap


class MockTransport:
    def __init__(self, geometry, task=1, sensor_kind='ir', detection_m=1.10):
        self.g = geometry.validate()
        self.task = task
        self.obstacles = [(4.0, 0.0), (8.0, 0.4)] if task == 2 else []
        self.sensor_kind = sensor_kind
        self.detection_m = detection_m
        self.time = 0.0
        self.last_command = None
        self.received_at = -math.inf
        self.seq = 0
        self.boot_id = 'software-mock-1'
        self.x = self.y = self.yaw = 0.0
        self.left = self.right = self.rate = 0.0
        self.v = self.w = 0.0
        self.closed = False
        self.drop_feedback = False
        self.range_valid = self.imu_valid = True
        self.estop = False
        self.fault = ''

    def write(self, raw):
        p = decode(raw)
        if p['type'] != 'cmd':
            raise ValueError('Expected command')
        if self.last_command and p['session'] == self.last_command['session'] and p['seq'] <= self.last_command['seq']:
            raise ValueError('Replayed command')
        self.last_command = p
        self.received_at = self.time
        return len(raw)

    def advance(self, now):
        dt = now-self.time
        self.time = now
        p = self.last_command
        enabled = bool(p and p['enable'] and not self.estop and not self.fault
                       and 0 <= now-self.received_at <= p['ttl_ms']/1000)
        target_v = p['v_mps'] if enabled else 0.0
        target_w = p['w_radps'] if enabled else 0.0
        # Crude first-order drive response is deliberately distinct from the controller.
        alpha = 1-math.exp(-max(0, dt)/0.08)
        self.v += alpha*(target_v-self.v)
        self.w += alpha*(target_w-self.w)
        l, r = wheels(self.v, self.w, self.g)
        self.left += l*dt*self.g.ticks_per_revolution/(2*math.pi)
        self.right += r*dt*self.g.ticks_per_revolution/(2*math.pi)
        self.x += self.v*dt*math.cos(self.yaw+self.w*dt/2)
        self.y += self.v*dt*math.sin(self.yaw+self.w*dt/2)
        self.yaw = wrap(self.yaw+self.w*dt)

    def distance(self):
        closest = 4.0
        if self.task == 2:
            for x, y in self.obstacles:
                dx, dy = x-self.x, y-self.y
                forward = dx*math.cos(self.yaw)+dy*math.sin(self.yaw)-0.15
                side = -dx*math.sin(self.yaw)+dy*math.cos(self.yaw)
                if forward > 0 and abs(side) < 0.16:
                    closest = min(closest, max(0.0, forward-0.10))
        return closest

    def read(self):
        if self.drop_feedback or not self.last_command:
            return b''
        self.seq += 1
        return encode(dict(v=1, type='feedback', boot_id=self.boot_id,
                           session=self.last_command['session'], seq=self.seq,
                           ack=self.last_command['seq'], uptime_ms=round(self.time*1000),
                           sample_ms=round(self.time*1000),
                           left_ticks=round(self.left), right_ticks=round(self.right),
                           gyro_z_radps=self.w,
                           sensor_kind=self.sensor_kind,
                           obstacle_detected=self.distance() <= self.detection_m,
                           obstacle_valid=self.range_valid,
                           front_m=self.distance() if self.sensor_kind=='range' else None,
                           range_valid=self.range_valid if self.sensor_kind=='range' else False, imu_valid=self.imu_valid,
                           estop=self.estop, fault=self.fault))

    def lane(self, now, target, desired_index, lookahead=0.4):
        # Perfect synthetic lane observation from world truth, not the estimator.
        center = desired_index*0.4
        lateral = (center-self.y)/math.cos(self.yaw)-lookahead*math.tan(self.yaw)
        return Lane(now, 0.0, True, True, False, 0.95, lateral, -self.yaw,
                    lookahead, 0.4, 'synthetic_ground', 'synthetic', target,
                    'software_mock', 'software_mock', self.x, self.y, self.yaw)

    def close(self):
        self.closed = True
