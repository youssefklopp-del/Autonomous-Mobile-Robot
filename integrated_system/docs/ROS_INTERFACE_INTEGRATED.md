# Integrated ROS 2 interface

Wall-clock hardware/software-peer nodes use steady watchdog timers. They run
with `use_sim_time=false`; do not pause them using a Gazebo `/clock`.
Use one shared clock domain, preferably one Pi, for the stamped commands and
camera observations. If split across computers, synchronize clocks and measure
transport latency. Camera stamps are HOST RECEIPT, not exposure time.

| Topic | Type | Producer -> consumer |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | OpenCV camera -> vision |
| `/vision/lane` | `amr_vision_msgs/msg/LaneEstimate` | Vision (or mock only) -> controller |
| `/vision/target_lane` | `std_msgs/msg/String` | Controller -> vision |
| `/vision/tracking_hint` | `geometry_msgs/msg/PointStamped` | Controller -> vision, desired lane Y at lookahead |
| `/control/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Controller -> driver |
| `/system/enable` | `std_msgs/msg/Bool` | Explicit operator request -> controller and driver |
| `/robot/state` | `amr_robot_msgs/msg/RobotState` | Driver/estimator -> controller |
| `/odom` | `nav_msgs/msg/Odometry` | Encoder + gyro estimator -> diagnostics/localization consumers |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | Driver -> diagnostics (gyro only; no absolute orientation) |
| `/sensors/front_ir` | `std_msgs/msg/Bool` | Driver -> diagnostics; semantics true=obstacle |
| `/sensors/front_range` | `sensor_msgs/msg/Range` | Driver -> diagnostics only when a real range source exists |
| `/driver/status` | `std_msgs/msg/String` JSON | Driver state and fault diagnostics |
| `/control/status` | `std_msgs/msg/String` JSON | Task state, reason and manoeuvre count |
| `/mock/fault` | `std_msgs/msg/String` | Test-only injection; subscriber exists ONLY in mock mode |
| `/tf` | `tf2_msgs/msg/TFMessage` | Estimator publishes odom -> base_link |

Camera and raw sensor topics use best-effort QoS. Control, state, lane and
status messages use reliable volatile QoS with bounded queues. Enable commands
are NOT latched: restarting never silently re-enables the drive. Exactly one
controller publishes motion commands. A second command publisher is a graph
configuration error; isolate manual experiments from the operational stack.

## Metric signs

`base_link`: X forward, Y left, Z up. Positive `angular.z` turns left.
`LaneEstimate.lateral_error_m` is the target lane centre's Y at `lookahead_m`,
not a signed robot displacement from the lane. Positive means steer left.
Lane heading is the target lane direction relative to the robot's X axis.
The pixel error's sign is a DIFFERENT contract; it is never used as metres.

Before following, the controller requires the vehicle centred/aligned at the
start, valid flags, sufficient confidence, expected frame/scope, consistent
lane width/lookahead and several distinct fresh observations. Physical mode
requires `valid`, `metric_valid`, `control_ready`, scope `robot`, frame
`base_link` and nonempty calibration identifiers.

Lane control uses base lateral error `e = lane_Y_at_L - L*tan(lane_heading)`.
The provisional yaw command is `ky*e + kh*lane_heading - kr*bias_corrected_gyro`.
Commands are saturated and ramp-limited; emergency/invalid-state zero commands
bypass ramps. Wheel PID remains on the ESP.

## Two-lane identity

Task 2 initially requests `right`; three visible boundaries establish that
pair. The initial camera observation anchors the straight road in odom.
After anchoring, `tracked` uses the encoder/IMU pose to predict the desired
lane's centre at the common lookahead. The PointStamped hint has frame
`base_link`, desired Y in `point.y`, and a fresh stamp. X/Z are unused.

Vision considers adjacent measured boundary pairs and accepts exactly one
whose metric centre matches the prediction within `tracking_tolerance_m`.
A single boundary is always invalid. Two visible boundaries alone do not
prove identity: they must also match the fresh prediction. Missing/stale hints,
ambiguous pairs or excessive residuals produce explicit invalid observations.

Lane changes follow a quintic lateral path in the anchored straight-road frame:
`q(u)=10u^3-15u^4+6u^5`, with measured odom forward progress `u`, not elapsed time.
Curvature feedforward, lateral correction and gyro-damped heading correction
produce body commands. The target lane changes only after sensor detection;
4 m and 8 m are NOT trigger positions in the controller. They exist only in
the example world and assignment. Lane-change settling must be confirmed by
fresh target-lane observations before counting a completed manoeuvre.

The system tolerates at most a short configured lane-observation gap during
the manoeuvre (0.45 s by default). It stops rather than running a long blind
turn. Actual camera FOV, mapping area and target-lane visibility through the
whole manoeuvre must therefore be tested. This design handles the specified
straight course; it is not a general curved-road or arbitrary-obstacle planner.

## Frames and estimator limits

Encoder differences provide travelled distance and wheel-based heading.
A complementary blend of integrated bias-corrected gyro and wheel heading
provides local orientation. There is no GPS, map localization or absolute yaw
claim. The initial road anchor and odom finish criterion can drift; validate
10 m distance/heading against independent measurements. Restart between runs.

The driver publishes a relative odom -> base_link transform. Final measured
camera, IMU and range sensor extrinsics belong in the team's robot description
and robot_state_publisher/static TF setup. The included CAD handover is a
reference, not an automatically loaded calibrated transform. Firmware must
already express the supplied gyro Z rate in verified robot axes.

## State machine

```mermaid
stateDiagram-v2
    [*] --> DISARMED
    DISARMED --> WAITING: explicit enable
    WAITING --> ACQUIRE: measured inputs ready
    ACQUIRE --> FOLLOW: target confirmed
    FOLLOW --> CHANGE: obstacle detected
    CHANGE --> SETTLE: target pose reached
    SETTLE --> FOLLOW: lane confirmed
    FOLLOW --> COMPLETE: finish reached
    FOLLOW --> FAULT: invalid inputs
    CHANGE --> FAULT: tracking lost
    SETTLE --> FAULT: reacquisition failed
    FAULT --> WAITING: diagnosed and explicitly restarted
```

Task 1 does not enter CHANGE. Any detected obstacle stops that task. Task 2
allows two successful changes, right -> left -> right. Unexpected further
obstacles stop the robot. ESP faults require stack restart after diagnosis;
the diagram's restart transition does not imply that a remote enable clears
a physical E-stop or a driver fault latch.

Primary references used for the adapters:
[ROS 2 Jazzy QoS](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html),
[REP-103](https://www.ros.org/reps/rep-0103.html),
[pySerial API](https://pyserial.readthedocs.io/en/latest/pyserial_api.html),
[OpenCV calibration](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html).
