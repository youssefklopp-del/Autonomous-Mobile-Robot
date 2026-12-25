"""Task supervisor and tracking controller. No ROS or hardware imports.

Coordinates: X forward, Y left, positive yaw counterclockwise.
Vision error is lane-center Y at lookahead (NOT robot-minus-lane error).
All configuration values are provisional until measured/tuned on the vehicle.
"""
from dataclasses import dataclass
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(a, lo, hi):
    return min(hi, max(lo, a))


@dataclass
class Config:
    task: int = 1
    physical: bool = False
    hardware_verified: bool = False
    sensors_verified: bool = False
    track_verified: bool = False
    speed: float = 0.10
    change_speed: float = 0.08
    max_w: float = 0.8
    accel: float = 0.20
    angular_accel: float = 1.5
    ky: float = 2.0
    kh: float = 1.8
    kr: float = 0.15
    lane_width: float = 0.4
    lookahead: float = 0.4
    robot_width: float = 0.24
    robot_length: float = 0.277
    base_to_front: float = 0.22
    base_to_rear: float = 0.057
    boundary_margin: float = 0.015
    task_length: float = 10.0
    # Metres before the finish where a lost lane (tape end seen by the forward camera) is allowed: the robot
    # then holds the road line on odometry + gyro until task_length. 0 = off (any lost lane faults).
    blind_finish: float = 0.0
    # Metres a lost lane is bridged on odometry + gyro in FOLLOW (short tape defects). 0 = off.
    gap_bridge: float = 0.0
    stop_margin: float = 0.15
    # lane_end: finish where the camera sees the tape end, not at an odometry distance (wheel slip overcounts).
    # When the lane is lost for lane_end_confirm m after lane_end_min_x, the tape ended lane_end_offset m ahead
    # of where it was last seen (the ROI row where coverage drops). task_length stays as the hard maximum. 0 = off.
    lane_end_offset: float = 0.0
    lane_end_min_x: float = 8.0
    lane_end_confirm: float = 0.25
    observation_timeout: float = 0.35
    sensor_timeout: float = 0.25
    confidence_min: float = 0.65
    obstacle_trigger: float = 1.10
    obstacle_sensor: str = 'ir'
    ir_min_detection_m: float = 1.10
    emergency_range: float = 0.18
    front_sensor_x: float = 0.15
    change_length: float = 0.85
    change_margin: float = 0.05
    change_timeout: float = 20.0
    settle_distance: float = 0.45
    lane_tolerance: float = 0.045
    heading_tolerance: float = 0.10
    frames_required: int = 4
    range_samples_required: int = 3
    # obstacle_confirm: a real obstacle stays at the same place on the floor while the robot drives toward it
    # (travel + range constant); motor vibration / floor echoes jump around. 0 = off.
    obstacle_confirm_travel: float = 0.0
    obstacle_spread: float = 0.15
    # ignore_obstacles: Task 1 only (no obstacles on the course): every ultrasonic reading is ignored
    ignore_obstacles: bool = False
    # steer_priority: real top wheel speed (m/s) at full motor power; 0 = off. Forward speed gives way so
    # the faster wheel never needs more than this and the wheel-speed difference that steers stays possible
    motor_max_mps: float = 0.0
    # brake_first: at high speed the sideways path (defined over distance) is too sharp to follow, so hold the
    # old lane and brake to change_speed before the path starts; brake = deceleration (m/s^2), 0 = use accel
    brake_first: bool = False
    brake: float = 0.0
    # settle_speed: speed while confirming the new lane after a change (0 = change_speed)
    settle_speed: float = 0.0
    wheel_track_m: float = 0.20
    max_lane_gap: float = 0.45
    max_path_error: float = 0.12
    max_heading_error: float = 1.05

    def validate(self):
        for key, value in vars(self).items():
            if value is None:
                raise ValueError('Measurement required: '+key)
            if isinstance(value, (int, float)) and not isinstance(value, bool) and not math.isfinite(value):
                raise ValueError('Non-finite config: ' + key)
        if self.task not in (1, 2):
            raise ValueError('task must be 1 or 2')
        if self.obstacle_sensor not in ('ir', 'range'):
            raise ValueError('obstacle_sensor must be ir or range')
        for name in ('hardware_verified', 'sensors_verified', 'track_verified', 'physical'):
            if type(getattr(self, name)) is not bool:
                raise ValueError(name + ' must be a JSON boolean')
        for name in ('speed', 'change_speed', 'max_w', 'accel', 'angular_accel', 'lane_width',
                     'lookahead', 'robot_width', 'robot_length', 'base_to_front', 'base_to_rear', 'task_length', 'observation_timeout',
                     'sensor_timeout', 'obstacle_trigger', 'emergency_range', 'change_length',
                     'change_timeout', 'settle_distance', 'lane_tolerance', 'heading_tolerance',
                     'max_lane_gap', 'max_path_error', 'max_heading_error'):
            if getattr(self, name) <= 0:
                raise ValueError(name + ' must be positive')
        if min(self.ky, self.kh, self.kr, self.boundary_margin, self.stop_margin,
               self.front_sensor_x, self.change_margin) < 0:
            raise ValueError('gains and margins must be nonnegative')
        if not 0 <= self.blind_finish <= min(self.task_length, 2.0):
            raise ValueError('blind_finish must be between 0 and min(task_length, 2.0) m')
        if not 0 <= self.gap_bridge <= 3.0:
            raise ValueError('gap_bridge must be between 0 and 3.0 m')
        if self.robot_width + 2*self.boundary_margin >= self.lane_width:
            raise ValueError('Robot and margins do not fit the lane')
        if abs(self.robot_length-self.base_to_front-self.base_to_rear) > .001:
            raise ValueError('robot_length must equal base_to_front + base_to_rear')
        if not 0 < self.confidence_min <= 1 or self.change_speed > self.speed:
            raise ValueError('Invalid confidence or change speed')
        for n in ('frames_required', 'range_samples_required'):
            if type(getattr(self, n)) is not int or getattr(self, n) < 1:
                raise ValueError(n + ' must be a positive integer')
        minimum_trigger = (self.change_length+self.change_margin+self.speed**2/(2*self.accel)
                           +max(0., self.base_to_front-self.front_sensor_x))
        if self.ignore_obstacles and self.task != 1:
            raise ValueError('ignore_obstacles is only allowed for Task 1')
        if self.obstacle_trigger <= self.emergency_range:
            raise ValueError('obstacle_trigger must exceed emergency_range')
        if self.task == 2 and self.obstacle_sensor == 'range' and self.obstacle_trigger <= minimum_trigger:
            raise ValueError('obstacle_trigger cannot fit the configured lane-change/stopping envelope')
        if self.ir_min_detection_m <= 0:
            raise ValueError('IR detection preview must be positive')
        if self.task == 2 and self.obstacle_sensor == 'ir' and self.ir_min_detection_m <= minimum_trigger:
            raise ValueError('Measured IR preview is too short for this trajectory; redesign/retest the manoeuvre or add a suitable range sensor')
        if self.task_length <= self.change_length + self.stop_margin:
            raise ValueError('Track too short')
        return self


@dataclass
class Lane:
    time: float
    source_age: float
    valid: bool
    metric_valid: bool
    control_ready: bool
    confidence: float
    lateral: float
    heading: float
    lookahead: float
    width: float
    frame: str
    scope: str
    target: str
    mount_id: str = ''
    mapping_id: str = ''
    # Pose sampled when this image was received, for prediction anchoring.
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


@dataclass
class Sensors:
    time: float
    x: float
    y: float
    yaw: float
    gyro: float
    distance: float
    range_valid: bool
    estop: bool
    fault: str
    link_ready: bool
    imu_valid: bool = True
    sensor_kind: str = 'ir'
    obstacle_detected: bool = False
    obstacle_valid: bool = True


@dataclass
class Command:
    v: float
    w: float
    state: str
    reason: str
    target: str
    hint: float | None


class Controller:
    def __init__(self, config):
        self.c = config.validate()
        self.state = 'DISARMED'
        self.reason = 'explicit_enable_required'
        self.armed = False
        self.lane = self.sensors = None
        self.last_tick = None
        self.last_v = self.last_w = 0.0
        self.last_lane_good = -math.inf
        self.good_frames = self.range_samples = 0
        self.travel, self.obs_p = 0.0, []
        self.road = self.bridge_from = None
        self.target_index = 0  # right=0, left=1; Task 1 also uses 0.
        self.changes = 0
        self.change = None
        self.settle_start = None
        self.target_requested_at = -math.inf
        self.ir_clear_seen = False
        self.ir_remaining = None
        self.previous_sensor = None
        self.anchor_time = -math.inf
        self.lane_seen_x = self.end_x = None
        self.recover = False  # never_stop: lane lost after a change; find it with the wide gate while driving on odometry
        self.emerg_samples = 0

    def enable(self, value, now):
        if type(value) is not bool:
            raise ValueError('Enable must be boolean')
        self.armed = value
        self.last_v = self.last_w = 0.0
        self.good_frames = self.range_samples = 0
        self.travel, self.obs_p = 0.0, []
        self.road = self.change = self.bridge_from = None
        self.target_index = self.changes = 0
        self.lane = None  # Explicit restart requires observations AFTER the request.
        self.recover = False
        self.lane_seen_x = self.end_x = None
        self.last_lane_good = -math.inf
        self.target_requested_at = now
        self.ir_clear_seen = False
        self.ir_remaining = None
        self.previous_sensor = None
        self.state = 'WAITING' if value else 'DISARMED'
        self.reason = 'waiting_for_inputs' if value else 'explicit_disable'

    def expected_target(self):
        # t1_tracked: Task 1 uses the same lane-under-the-robot picking as Task 2 ("single" needs exactly two
        # lines, and the granite seams/reflections add more)
        if self.road is not None:
            return 'tracked'
        return 'right'

    def set_sensors(self, s):
        self.sensors = s
        values = (s.time, s.x, s.y, s.yaw, s.gyro)
        if (not all(math.isfinite(v) for v in values)
                or (s.sensor_kind == 'range' and not math.isfinite(s.distance))):
            self.fail('nonfinite_sensor')
            return
        if s.sensor_kind == 'ir':
            if s.obstacle_valid and not s.obstacle_detected:
                self.ir_clear_seen = True
                self.ir_remaining = None
            elif s.obstacle_valid and self.ir_clear_seen:
                if self.ir_remaining is None:
                    if self.state in ('CHANGE', 'SETTLE'):
                        # A new beam entry during rotation is not a calibrated
                        # forward threshold crossing; no new preview can be inferred.
                        self.fail('new_ir_detection_during_manoeuvre')
                        return
                    # A measured conservative preview bound, NOT a range reading.
                    self.ir_remaining = self.c.ir_min_detection_m
                elif self.previous_sensor is not None:
                    self.ir_remaining -= math.hypot(s.x-self.previous_sensor.x, s.y-self.previous_sensor.y)
        if self.previous_sensor is not None:
            self.travel += math.hypot(s.x-self.previous_sensor.x, s.y-self.previous_sensor.y)
        self.previous_sensor = s
        # emerg_3: emergency stop needs 3 consecutive close range readings (single false echoes stopped the robot)
        close = s.sensor_kind == 'range' and s.range_valid and s.distance <= self.c.emergency_range
        self.emerg_samples = self.emerg_samples + 1 if close else 0
        # Count independent sensor samples, not controller ticks.
        detected = (s.range_valid and s.distance <= self.c.obstacle_trigger) if s.sensor_kind == 'range' else (s.obstacle_valid and s.obstacle_detected)
        if self.state in ('CHANGE', 'SETTLE'):
            detected = False  # us_turn_ignore: ultrasonic ignored while turning into / settling in the new lane
        if detected:
            self.range_samples += 1
            if s.sensor_kind == 'range':
                self.obs_p.append((self.travel, self.travel+s.distance))
                self.obs_p = [q for q in self.obs_p if self.travel-q[0] <= 0.30]
        else:
            self.range_samples = 0
            self.obs_p = []

    def obstacle_confirmed(self):
        c = self.c
        if self.range_samples < c.range_samples_required:
            return False
        if c.obstacle_confirm_travel <= 0 or self.sensors is None or self.sensors.sensor_kind != 'range':
            return True
        if len(self.obs_p) < 2 or self.obs_p[-1][0]-self.obs_p[0][0] < c.obstacle_confirm_travel:
            return False
        p = [q[1] for q in self.obs_p]
        return max(p)-min(p) <= c.obstacle_spread

    def lane_ok(self, lane):
        if lane is None:
            return False
        finite = (lane.time, lane.source_age, lane.confidence, lane.lateral, lane.heading,
                  lane.lookahead, lane.width, lane.x, lane.y, lane.yaw)
        if not all(math.isfinite(v) for v in finite):
            return False
        if not lane.valid or not lane.metric_valid or lane.confidence < self.c.confidence_min:
            return False
        if lane.source_age < -0.05 or lane.source_age > self.c.observation_timeout:
            return False
        # width_tol: low camera + uneven tiles move the measured width by several cm
        if abs(lane.width-self.c.lane_width) > 0.18 or abs(lane.lookahead-self.c.lookahead) > 0.02:
            return False
        if lane.time < self.target_requested_at or lane.target != self.expected_target():
            return False
        if self.c.physical:
            return (lane.control_ready and lane.scope == 'robot' and lane.frame == 'base_link'
                    and bool(lane.mount_id) and bool(lane.mapping_id))
        return lane.scope in ('robot', 'synthetic')

    def set_lane(self, lane):
        previous_time = self.lane.time if self.lane else -math.inf
        if self.state == 'FOLLOW' and not self.lane_ok(lane) and self.lane_ok(self.lane):
            return  # a blip: keep the last good lane; tick() still faults once it is older than observation_timeout
        self.lane = lane
        if self.lane_ok(lane) and lane.time > previous_time:
            self.good_frames += 1
            self.last_lane_good = lane.time-max(0.0, lane.source_age)
        else:
            self.good_frames = 0

    def road_pose(self, s=None):
        s = s or self.sensors
        x0, y0, theta = self.road
        dx, dy = s.x-x0, s.y-y0
        return (math.cos(theta)*dx+math.sin(theta)*dy,
                -math.sin(theta)*dx+math.cos(theta)*dy, wrap(s.yaw-theta))

    def camera_anchor(self, l, a=0.15):
        """camera_anchor: blend the odom road line toward the camera-measured one (keeps along-track x)."""
        self.anchor_time = l.time
        x0, y0, theta = self.road
        theta_m = wrap(l.yaw+l.heading)
        base_y = l.lateral-l.lookahead*math.tan(l.heading)
        px, py = l.x-math.sin(theta_m)*base_y, l.y+math.cos(theta_m)*base_y   # measured lane-centre point
        xp = math.cos(theta)*(px-x0)+math.sin(theta)*(py-y0)
        yp = -math.sin(theta)*(px-x0)+math.cos(theta)*(py-y0)
        tn = wrap(theta+a*wrap(theta_m-theta))
        yn = yp+a*(self.target_index*self.c.lane_width-yp)
        self.road = (px-xp*math.cos(tn)+yn*math.sin(tn), py-xp*math.sin(tn)-yn*math.cos(tn), tn)

    def predicted_center(self):
        if self.road is None or self.sensors is None:
            return None
        _, y, heading = self.road_pose()
        if not all(math.isfinite(v) for v in (y, heading)) or abs(heading) >= self.c.max_heading_error:
            return None
        bias = self.slip_bias() if self.state in ('CHANGE', 'SETTLE') or self.recover else 0.0
        return ((self.target_index*self.c.lane_width-y)/math.cos(heading)
                -self.c.lookahead*math.tan(heading)+bias)

    def slip_bias(self):
        # slip_bias: on a slippery floor the real sideways move is shorter than odometry says, so the new
        # lane centre is expected a bit further in the change direction (+y = left)
        # measured on granite: the sideways move is 0.2-0.5 m for a planned 0.4 m, so look 0.10 m further in the change direction
        return 0.07 if self.target_index == 1 else -0.07

    def fail(self, reason):
        self.state = 'FAULT'
        self.reason = reason
        self.armed = False
        self.last_v = self.last_w = 0.0

    def stop(self, reason, state=None):
        if state:
            self.state = state
        self.reason = reason
        self.last_v = self.last_w = 0.0
        return Command(0.0, 0.0, self.state, reason, self.expected_target(), self.predicted_center())

    def tick(self, now):
        c = self.c
        dt = 0.05 if self.last_tick is None else now-self.last_tick
        self.last_tick = now
        if dt <= 0 or dt > c.sensor_timeout:
            if self.armed:
                self.fail('controller_deadline_missed')
            return self.stop(self.reason)
        if not self.armed:
            return self.stop(self.reason)
        if c.physical and not (c.hardware_verified and c.sensors_verified and c.track_verified):
            return self.stop('physical_configuration_not_verified', 'WAITING')
        s = self.sensors
        if s is None:
            return self.stop('waiting_for_sensors', 'WAITING')
        if now-s.time > c.sensor_timeout or now < s.time or not s.link_ready:
            self.fail('sensor_or_link_timeout')
            return self.stop(self.reason)
        sensor_valid = s.range_valid if s.sensor_kind == 'range' else s.obstacle_valid
        if c.ignore_obstacles:
            sensor_valid = True  # ignore_obstacles: a missing ultrasonic echo cannot stop Task 1
        if (s.estop or s.fault or not s.imu_valid or not sensor_valid
                or s.sensor_kind != c.obstacle_sensor):
            self.fail('estop_or_sensor_fault:' + s.fault)
            return self.stop(self.reason)
        clearance = s.distance if s.sensor_kind == 'range' else self.ir_remaining
        if (not c.ignore_obstacles and clearance is not None and clearance <= c.emergency_range and self.state not in ('CHANGE', 'SETTLE')
                and (s.sensor_kind != 'range' or self.emerg_samples >= 3)):  # us_turn_ignore, emerg_3
            self.fail('emergency_obstacle')
            return self.stop(self.reason)
        lane_fresh = (self.lane_ok(self.lane) and 0 <= now-self.lane.time <= c.observation_timeout
                      and now-self.lane.time+max(0.0, self.lane.source_age) <= c.observation_timeout)
        if self.road is None:
            if c.obstacle_sensor == 'ir' and not self.ir_clear_seen:
                return self.stop('ir_must_start_clear_then_detect_new_obstacle', 'WAITING')
            if not lane_fresh or self.good_frames < c.frames_required:
                return self.stop('waiting_for_valid_metric_lane', 'WAITING')
            l = self.lane
            if abs(l.heading) > c.heading_tolerance or abs(l.lateral-l.lookahead*math.tan(l.heading)) > c.lane_tolerance:
                return self.stop('place_robot_centered_and_aligned_at_start', 'WAITING')
            # Origin on initial lane centre; direction from camera, expressed in odom.
            theta = wrap(l.yaw+l.heading)
            base_y = l.lateral-l.lookahead*math.tan(l.heading)
            self.road = (l.x-math.sin(theta)*base_y, l.y+math.cos(theta)*base_y, theta)
            self.state = 'ACQUIRE'
            self.target_requested_at = now
            self.good_frames = 0
            return self.stop('road_reference_initialized')
        if self.state == 'ACQUIRE':
            if lane_fresh and self.good_frames >= c.frames_required:
                self.state = 'FOLLOW'
            elif now-self.target_requested_at > 3.0:
                self.fail('initial_target_not_acquired')
                return self.stop(self.reason)
            else:
                return self.stop('acquiring_road_lane')
        x, y, heading = self.road_pose()
        if x < -0.10 or abs(heading) > c.max_heading_error:
            self.fail('pose_outside_tracking_envelope')
            return self.stop(self.reason)
        if self.state == 'COMPLETE':
            return self.stop('task_complete')
        if c.lane_end_offset > 0 and (c.task == 1 or self.changes >= 2) and self.state in ('FOLLOW', 'FINISH'):
            if lane_fresh:
                self.lane_seen_x, self.end_x = x, None  # tape still in view: the end is not reached yet
            elif (self.lane_seen_x is not None and self.lane_seen_x >= c.lane_end_min_x
                  and x-self.lane_seen_x >= c.lane_end_confirm and self.end_x is None):
                self.end_x = self.lane_seen_x+c.lane_end_offset
        # The odom reference point must reach the finish line, not stop short.
        if x >= c.task_length or (self.end_x is not None and x >= self.end_x):
            if c.task == 2 and self.changes != 2:
                self.fail('finish_reached_without_two_sensor_triggered_changes')
                return self.stop(self.reason)
            self.state = 'COMPLETE'
            return self.stop('task_complete')
        footprint_half_y = (c.robot_width*abs(math.cos(heading))+c.robot_length*abs(math.sin(heading)))/2
        footprint_center_y = y+(c.base_to_front-c.base_to_rear)*math.sin(heading)/2
        lower = -c.lane_width/2+c.boundary_margin
        upper = (1.5 if c.task == 2 else 0.5)*c.lane_width-c.boundary_margin
        if footprint_center_y-footprint_half_y < lower or footprint_center_y+footprint_half_y > upper:
            self.fail('outer_road_footprint_margin_exceeded')
            return self.stop(self.reason)
        if lane_fresh and self.state in ('FOLLOW', 'SETTLE', 'FINISH'):
            # lane_gate: a camera lane far from where odometry puts the target lane is a wrong tape pair
            # (tile seam / far tape in poor light); drive on odometry instead of steering onto it
            l = self.lane
            expected = (self.target_index*c.lane_width-y)/math.cos(heading)
            base_cam = l.lateral-l.lookahead*math.tan(l.heading)
            if self.state == 'SETTLE' or self.recover:
                if abs(base_cam-(expected+self.slip_bias())) > 0.25:  # the other lane sits >= 0.30 from this window
                    lane_fresh = False
                elif self.recover:
                    self.recover = False  # found the lane again: camera_anchor pulls odometry onto it
            elif abs(base_cam-expected) > 0.10 or abs(base_cam) > (c.lane_width-c.robot_width)/2-c.boundary_margin:
                lane_fresh = False  # gate2: one bad pair (tape+seam/reflection) must not stop the run; odometry holds the line
        # final_zone_blind: the camera looks ~1 m ahead, so near the finish it sees past the tape end -> odometry only
        final_zone = c.blind_finish > 0 and x >= c.task_length-c.blind_finish
        if self.state == 'FINISH' and not final_zone and lane_fresh and self.good_frames >= c.frames_required:
            self.state = 'FOLLOW'  # back_to_camera: the lane is seen well again, steer on it
        if self.state == 'FOLLOW' and (final_zone or (not lane_fresh and c.gap_bridge > 0)):
            self.state = 'FINISH'  # tape end (final zone) or a short tape defect: hold the road line on odometry
            self.bridge_from = None if final_zone else x
        if self.state == 'FINISH' and self.bridge_from is not None:
            if lane_fresh or final_zone:
                self.bridge_from = None if final_zone else x  # gap measured from the last good lane
            # never_stop: no distance limit; odometry holds the lane until the camera is trusted again
        if (self.state in ('FOLLOW', 'SETTLE') or (self.state == 'FINISH' and not final_zone)) and lane_fresh and self.lane.time > self.anchor_time:
            self.camera_anchor(self.lane)
            x, y, heading = self.road_pose()
        if self.state not in ('CHANGE', 'FINISH', 'SETTLE') and not lane_fresh:
            self.fail('lane_invalid_or_stale')
            return self.stop(self.reason)
        if self.state == 'CHANGE' and (now-self.last_lane_good > c.max_lane_gap):
            self.fail('lane_identity_lost_during_change')
            return self.stop(self.reason)
        # straight_hold: while the lane is briefly lost (FINISH with bridge_from set) the obstacle check still runs
        goal = c.task_length if self.end_x is None else min(c.task_length, self.end_x)
        # beyond_finish: after both changes, a wall/bench/people farther than the remaining track is not on the course
        beyond_finish = ((c.task == 1 or self.changes >= 2) and clearance is not None and clearance > goal-x+0.3)
        if (self.state == 'FOLLOW' or (self.state == 'FINISH' and self.bridge_from is not None and not final_zone)) and self.obstacle_confirmed() and not beyond_finish and not c.ignore_obstacles:
            if c.task == 1 or self.changes >= 2:
                self.fail('unexpected_obstacle')
                return self.stop(self.reason)
            required = (c.change_length+c.change_margin+c.speed**2/(2*c.accel)
                        +max(0., c.base_to_front-c.front_sensor_x))
            # late_change: an angled box reflects the ultrasound away and is only seen close; the quintic change is
            # >90% sideways after 0.75*change_length, so still change lanes if at least that much room is left
            if clearance is None or clearance < min(required, 0.75*c.change_length+0.05) or x+c.change_length+c.settle_distance >= c.task_length-c.stop_margin:
                self.fail('insufficient_lane_change_distance')
                return self.stop(self.reason)
            old_index = self.target_index
            self.target_index = 1-old_index
            self.change = (x, old_index*c.lane_width, self.target_index*c.lane_width, now)
            self.target_requested_at = now
            self.good_frames = 0
            self.range_samples = 0
            self.state = 'CHANGE'
        if self.state == 'CHANGE':
            x0, y0, y1, started = self.change
            if now-started > c.change_timeout:
                self.fail('lane_change_timeout')
                return self.stop(self.reason)
            if c.brake_first and self.last_v > c.change_speed+0.03 and now-started < 1.5:
                x0 = x  # brake_first: the path starts once the robot is slow enough
                self.change = (x0, y0, y1, started)
            u = clamp((x-x0)/c.change_length, 0.0, 1.0)
            q = 10*u**3-15*u**4+6*u**5
            dq = (30*u**2-60*u**3+30*u**4)/c.change_length
            ddq = (60*u-180*u**2+120*u**3)/(c.change_length**2)
            ref = y0+(y1-y0)*q
            slope = (y1-y0)*dq
            curvature = (y1-y0)*ddq/(1+slope*slope)**1.5
            error = ref-y
            if abs(error) > c.max_path_error:
                self.fail('lane_change_path_error')
                return self.stop(self.reason)
            v = c.change_speed
            w = v*curvature+c.ky*error+c.kh*wrap(math.atan(slope)-heading)-c.kr*s.gyro
            if u >= 1 and abs(y-y1) <= c.lane_tolerance and abs(heading) <= c.heading_tolerance:
                self.state = 'SETTLE'
                self.settle_start = x
                self.good_frames = 0
        elif self.state == 'SETTLE' and not lane_fresh:
            # settle_blind: new lane not yet confirmed by the camera; hold its centre on odometry for a short distance
            v = c.settle_speed if c.settle_speed > 0 else c.change_speed
            if x-self.settle_start > c.settle_distance+1.0:
                self.changes += 1  # never_stop: the change is done on odometry; keep looking for the lane while driving
                self.state, self.bridge_from, self.recover, self.range_samples = 'FINISH', x, True, 0
                v = c.speed
            w = c.ky*(self.target_index*c.lane_width-y)-c.kh*heading-c.kr*s.gyro
        elif self.state == 'FINISH':
            # Same road-frame tracking law as CHANGE, on a straight reference at the current lane centre.
            v = c.speed
            w = c.ky*(self.target_index*c.lane_width-y)-c.kh*heading-c.kr*s.gyro
        else:
            l = self.lane
            base_error = l.lateral-l.lookahead*math.tan(l.heading)
            allowable = (c.lane_width-c.robot_width)/2-c.boundary_margin
            v = (c.settle_speed if c.settle_speed > 0 else c.change_speed) if self.state == 'SETTLE' else c.speed
            w = c.ky*base_error+c.kh*l.heading-c.kr*s.gyro
            if abs(base_error) > allowable and self.state != 'SETTLE':
                self.state, self.bridge_from = 'FINISH', x  # never_stop: distrust this lane, hold the road line on odometry
                w = c.ky*(self.target_index*c.lane_width-y)-c.kh*heading-c.kr*s.gyro
            if self.state == 'SETTLE' and x-self.settle_start >= c.settle_distance:
                if self.good_frames >= c.frames_required and abs(base_error) <= c.lane_tolerance and abs(l.heading) <= c.heading_tolerance:
                    self.changes += 1
                    self.state = 'FOLLOW'
                    self.range_samples = 0
                elif x-self.settle_start > c.settle_distance+1.0:
                    self.changes += 1  # never_stop: accept the change, keep steering on the camera lane
                    self.state, self.bridge_from, self.range_samples = 'FINISH', x, 0
        w = clamp(w, -c.max_w, c.max_w)
        # Limit speed as angular demand grows. Emergency stops intentionally bypass ramps.
        v *= max(0.4, 1-abs(w)/(2*c.max_w))
        if c.motor_max_mps > 0:  # steer_priority
            v = min(v, max(0.05, c.motor_max_mps-abs(w)*c.wheel_track_m/2))
        goal = c.task_length if self.end_x is None else min(c.task_length, self.end_x)
        v = min(v, max(0.06, math.sqrt(2*c.accel*max(0, goal-x))))  # crawl_to_line: motors stall below ~0.05 m/s
        self.last_v = clamp(v, self.last_v-(c.brake if c.brake > 0 else c.accel)*dt, self.last_v+c.accel*dt)
        self.last_w = clamp(w, self.last_w-c.angular_accel*dt, self.last_w+c.angular_accel*dt)
        self.reason = 'tracking'
        return Command(self.last_v, self.last_w, self.state, self.reason,
                       self.expected_target(), self.predicted_center())
