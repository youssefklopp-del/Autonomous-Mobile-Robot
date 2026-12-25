> Baseline Workbench reference. For the integrated version, use `INTEGRATION_AND_DELIVERY_GUIDE_EN.md`, `docs/ROS_INTERFACE_INTEGRATED.md` and `validation/VALIDATION_REPORT.md`.

# ROS 2 Jazzy interface and ownership

Producer: Michael/Bola vision. Consumer: Makarios high-level tracking/planning; Basyouni provides image/TF/driver infrastructure. The proposed contract needs team review before final integration.

| Topic | Type | Purpose |
|---|---|---|
| /camera/image_raw (configurable) | sensor_msgs/msg/Image | Source BGR/RGB image; driver supplies acquisition stamp and optical frame |
| /vision/lane | amr_vision_msgs/msg/LaneEstimate | Current estimate or explicit invalid/timeout status |
| /vision/target_lane | std_msgs/msg/String | Request single, left or right; decision belongs to planner |
| /vision/overlay | sensor_msgs/msg/Image | Throttled diagnostic BGR overlay |
| /vision/mask | sensor_msgs/msg/Image | Throttled mono8 mask |

Input QoS is BEST_EFFORT / KEEP_LAST / depth 1. Estimates use the default reliable ROS publisher depth 10. Check compatibility and load on the actual graph; these are implementation choices, not instructor requirements.

Header stamp retains the source image timestamp. published_stamp records publication time. image_frame_id retains the camera frame. For metric estimates header.frame_id is bench_ground/synthetic_ground/base_link as actually configured; for pixel-only/invalid data it is the input optical frame. The driver must use an optical-frame convention and a meaningful acquisition stamp. A host receipt stamp is not exposure timing. Clock synchronization matters if the producer and consumer run on different computers.

| Fields | Units / contract |
|---|---|
| valid | Current image has sufficient lane evidence; does not certify physical control readiness |
| metric_valid | Meter/radian outputs satisfy configured measured mapping checks |
| control_ready | Requires robot scope, measured/validated mount declarations, robot base frame and undistorted mapping; bench outputs are false |
| lateral_error_px, sample_row_px | Smoothed image-center minus lane center, and near scan row in pixels; not automatically robot-center error |
| heading_image_rad | Image-space line tilt; not a ground heading |
| lateral_error_m, heading_error_rad | Signed lane error at a common configured ground X lookahead; X forward, Y left |
| confidence | Uncalibrated geometry/coverage heuristic; not a probability |
| mapping_scope, profile, mount_id | Distinguish synthetic, bench and robot setups |
| processing_ms | Core processing time only; excludes USB read and file/UI writes |
| source_age_s | ROS clock now minus source image stamp at processing start |

Unavailable numbers are null in standalone JSON and NaN in ROS float fields, accompanied by validity flags. Consumers must check flags and finite values. Never silently replace unavailable meter values with pixel values.

Core rejects stale/future/out-of-order images, resets smoothing after invalid evidence or target changes, and handles backward simulation-clock jumps. ROS watchdog uses a steady clock timer and publishes image_timeout and clears cached smoothing when no images arrive within timeout_s (0.5 s default, a provisional value), including a paused simulation. End-to-end latency under CPU starvation is not guaranteed by a timer; the controller also needs its own observation-age watchdog. Verify under realistic load.

This baseline fits straight boundaries over a local ROI. Sharp bends, intersections, curved tracks and lane identity through a switching maneuver are outside the demonstrated synthetic cases. Do not interpret an explicit left/right pair selection as a completed lane-change tracker.

On invalid target commands the ROS adapter blocks valid output until a valid target is received. A single visible boundary is invalid. With three boundaries single mode is ambiguous; left/right uses the left/right pair. If only two boundaries are visible during an explicit switch request, target_lane_not_observable is published. Full switching identity tracking and its controller fallback must be validated with Makarios; this contract does not generate a lane-change trajectory.

The node publishes no cmd_vel, PWM or motor-enable command. The controller owns its speed reduction/stop policy for stale/invalid observations. Bench data must not be treated as vehicle validation.

Build and runtime on Jazzy remain target checks: colcon build, interface generation, driver image compatibility, topic rates, input frame IDs/stamps, invalid-data behavior and disconnect watchdog. Static parsing in Windows cannot prove these.
