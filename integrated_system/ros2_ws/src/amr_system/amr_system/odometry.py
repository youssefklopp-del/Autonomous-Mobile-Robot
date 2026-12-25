"""Encoder odometry with complementary gyro/wheel heading estimation."""
from dataclasses import dataclass
import math
from .control import wrap


@dataclass
class Geometry:
    wheel_radius_m: float = 0.0325
    track_width_m: float = 0.20
    ticks_per_revolution: int = 1440
    max_wheel_radps: float = 12.0
    gyro_weight: float = 0.8
    gyro_bias_radps: float = 0.0

    def validate(self):
        if any(x is None for x in vars(self).values()):
            raise ValueError('Measure wheel geometry and encoder resolution before hardware mode')
        if not all(math.isfinite(x) and x > 0 for x in (self.wheel_radius_m, self.track_width_m,
                                                      self.ticks_per_revolution, self.max_wheel_radps)):
            raise ValueError('Invalid robot geometry')
        if (type(self.ticks_per_revolution) is not int or not math.isfinite(self.gyro_bias_radps)
                or not 0 <= self.gyro_weight <= 1):
            raise ValueError('Invalid encoder resolution or gyro weight')
        return self


class Estimator:
    def __init__(self, geometry):
        self.g = geometry.validate()
        self.last = None
        self.x = self.y = self.yaw = self.v = self.w = 0.0
        self.auto_bias = 0.0  # extra gyro bias learned while the wheels are still

    def update(self, time_s, left_ticks, right_ticks, gyro):
        if not all(math.isfinite(x) for x in (time_s, gyro)):
            raise ValueError('Non-finite odometry input')
        if self.last is None:
            self.last = (time_s, left_ticks, right_ticks)
            return
        t0, l0, r0 = self.last
        dt = time_s-t0
        if not 0 < dt <= 0.5:
            raise ValueError('Odometry timing discontinuity')
        dl = (left_ticks-l0)*2*math.pi/self.g.ticks_per_revolution
        dr = (right_ticks-r0)*2*math.pi/self.g.ticks_per_revolution
        if max(abs(dl), abs(dr)) > self.g.max_wheel_radps*dt + 2*math.pi/self.g.ticks_per_revolution:
            raise ValueError('Encoder discontinuity/implausible wheel speed')
        ds = self.g.wheel_radius_m*(dl+dr)/2
        wheel_delta = self.g.wheel_radius_m*(dr-dl)/self.g.track_width_m
        if left_ticks == l0 and right_ticks == r0:
            # auto_bias: a wheeled robot with both encoders still is not rotating; learn the residual bias
            self.auto_bias += 0.02*(gyro-self.g.gyro_bias_radps-self.auto_bias)
            angle = 0.0
        else:
            g_rate = gyro-self.g.gyro_bias_radps-self.auto_bias
            if abs(g_rate-wheel_delta/dt) > 1.5:
                g_rate = wheel_delta/dt  # gyro_spike: motor noise on the IMU bus; slip never differs by >1.5 rad/s
                self.gyro_spikes = getattr(self, 'gyro_spikes', 0)+1
            angle = self.g.gyro_weight*g_rate*dt+(1-self.g.gyro_weight)*wheel_delta
        self.x += ds*math.cos(self.yaw+angle/2)
        self.y += ds*math.sin(self.yaw+angle/2)
        self.yaw = wrap(self.yaw+angle)
        self.v = ds/dt
        self.w = angle/dt
        self.last = (time_s, left_ticks, right_ticks)


def wheels(v, w, geometry):
    """Return LEFT and RIGHT angular speed in rad/s (not PWM)."""
    g = geometry.validate()
    left = (v-w*g.track_width_m/2)/g.wheel_radius_m
    right = (v+w*g.track_width_m/2)/g.wheel_radius_m
    scale = max(1, abs(left)/g.max_wheel_radps, abs(right)/g.max_wheel_radps)
    return left/scale, right/scale
