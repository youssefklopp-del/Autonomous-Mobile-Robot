# AMR: integration, hardware validation and final delivery

Prepared 17 December 2026. Target: Raspberry Pi, Ubuntu 24.04, ROS 2 Jazzy.
Confirmed by Michael: obstacle sensor output is digital IR HIGH/LOW;
Pi-to-ESP connection is USB serial.

## 1. What this package completes

This bundle adds executable software components to the existing Vision
Workbench: the packaged camera bridge, high-level task control, lane-change
supervision, encoder/IMU state estimation, USB serial driver, software ESP peer,
configuration profiles and development tests. All source is included.

It is a hardware-integration starting point, not a certificate that the real
robot is complete. ESP firmware compatibility, physical sensor suitability,
camera calibration, controller tuning, Pi runtime acceptance and actual task
results cannot be established without the target systems. No supplied source
has been flashed onto the ESP or tested with moving physical motors here.

| Component | Delivered | Remaining acceptance |
|---|---|---|
| Existing Workbench and calibration tools | Included | Regress on Pi and actual final camera images |
| OpenCV camera bridge | Standalone + ROS package | Real USB capture, resolution and latency |
| Task 1 high-level controller | Implemented | Gain tuning and 10 m hardware runs |
| Task 2 hybrid controller | Implemented | Sensor preview, lane visibility and swept path validation |
| Tracked lane-pair selection | Implemented | OpenCV/Pi tests and real switching images |
| Encoder + IMU estimator | Implemented | Encoder scale, axis alignment, bias and drift checks |
| USB serial Pi driver | Implemented | Match/implement the firmware protocol |
| Digital IR input | Implemented as boolean | Polarity, debounce, detection reliability and preview measurement |
| Real distance sensor interface | Supported | Actual ultrasonic/LiDAR installation and characterization |
| ESP wheel PID and motor pin mapping | External firmware responsibility | Basyouni's firmware, motor tests and watchdog |
| Software peer and behavior tests | Included and host-tested | Do not present as physical/Gazebo evidence |
| Full course simulation | Existing team work must be retained | Review/archive Makarios's ROS2 workspace and evidence |

### Sensor requirement that must be resolved

The original course description, Section 3.3, says all listed minimum sensors
must be installed and used: camera, IMU, ultrasonic or LiDAR, and wheel encoders.
It allows additional proximity sensors. Therefore **digital IR alone does not
meet the stated ultrasonic/LiDAR requirement**. This package supports the
confirmed IR input, but that does not waive the assignment requirement. Add
and use the required sensor, or obtain an explicit instructor-approved change
and retain that approval with the project evidence.

There is a separate engineering issue: a binary IR detector has no live range
measurement. Its measured preview must be long enough for the actual robot's
trajectory and clearance. The software peer's 1.10 m detection preview is a
fictional test assumption. Physical profiles deliberately leave this null.
If the real sensor detects at 0.80 m, the supplied illustrative manoeuvre
settings fail the conservative preview check (approximately 0.995 m required).
That is a reason to redesign/test the manoeuvre or improve sensing, not to
copy the software peer's number into a physical calibration file.

## 2. System organization

```mermaid
flowchart TD
    A["USB camera"] --> B["Vision: measured lane geometry"]
    B --> C["Hybrid task controller"]
    C --> D["USB driver and local estimator"]
    D --> E["ESP: wheel PID and motor driver"]
    E -->|"Encoders, gyro and obstacle input"| D
    D -->|"Pose and sensor state"| C
    C -->|"Predicted target lane"| B
```

The controller outputs stamped body velocity, not PWM. ESP firmware converts
body velocity to left/right wheel speed once and closes the wheel PID loops.
The Pi estimator combines signed encoder displacement with bias-corrected gyro
rate. The separate firmware watchdog must stop the motors even if the Pi dies.

Read `docs/ROS_INTERFACE_INTEGRATED.md` for signs, topics, states and timing.
Read `docs/ESP_PROTOCOL.md` with Basyouni before changing either interface.

## 3. Prepare the Pi

1. Extract the ZIP into `~/Downloads/AMR_Integrated_System`.
2. Open a terminal in that folder. Use the Pi's system Python, not a Windows
   virtual environment or an unrelated pip environment.
3. Confirm Ubuntu 24.04 and ROS 2 Jazzy are the installed combination:

   ```bash
   cd ~/Downloads/AMR_Integrated_System
   source /opt/ros/jazzy/setup.bash
   python3 --version
   echo "$ROS_DISTRO"
   ```

4. Install missing dependencies using the Pi's configured Ubuntu/ROS package
   sources. This bridge does not require `usb_cam`:

   ```bash
   sudo apt update
   sudo apt install python3-colcon-common-extensions python3-opencv python3-numpy python3-serial ros-jazzy-cv-bridge ros-jazzy-tf2-ros
   ```

   If apt reports the old ffmpeg/libav dependency problem, resolve that package
   state before the build. Preserve the error log; do not assume the install
   completed. Core ROS message/launch dependencies come from ROS 2 Jazzy.

5. Build and run the real target-side checks:

   ```bash
   bash tools/build_on_pi.sh
   python3 tools/offline_demo.py
   bash tools/ros_acceptance.sh
   ```

   The ROS acceptance script takes several minutes because it runs both 10 m
   software scenarios in real time, then injects feedback loss, reboot, E-stop
   and vision loss. It launches only software peers. No physical serial port
   is opened. It uses `ROS_DOMAIN_ID=77` unless already set. Use the same domain
   in all terminals for a manual test; use a separate domain from other robots.

6. Run the retained vision-only ROS smoke check after generating its images:

   ```bash
   source ros2_ws/install/setup.bash
   python3 workbench.py demo --out runs/vision_smoke
   python3 tools/ros_smoke.py --config runs/vision_smoke/demo_config.json
   ```

Expected: the build succeeds, all OpenCV tests execute rather than skip, both
software tasks reach COMPLETE, and injected faults command zero motion.
Save the resulting logs under `validation/`. A Windows syntax check cannot
replace these target-side checks.

## 4. Understand the three run modes

| Mode | Camera source | ESP source | Purpose |
|---|---|---|---|
| `mock` | Synthetic lane messages | Software peer | Test ROS messages, task states and watchdogs |
| `bench` | Real USB camera | Software peer | Verify camera-to-vision transport and bench calibration |
| `hardware` | Real USB camera | Physical USB serial | Run the measured physical system |

Manual software task:

```bash
bash tools/run_on_pi.sh mock 2
```

Second terminal, from the same folder and ROS domain:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 topic echo /driver/status --once
ros2 topic echo /control/status --once
ros2 topic pub --once /system/enable std_msgs/msg/Bool '{data: true}'
```

Wait for the driver to report `ready: true` before enabling. There is no
automatic start. Repeated enable messages reset the task, so do not run a
continuous `ros2 topic pub` for enable. Use `--once`.

```bash
ros2 topic pub --once /system/enable std_msgs/msg/Bool '{data: false}'
```

Disable before stopping the launch. After any physical E-stop or driver fault,
diagnose the cause, restore a safe state and restart the stack. An enable
request is not a substitute for a physical reset/repair.

## 5. Verify the real camera before mounting

Close any camera viewer or old camera node first; one process owns the device.

```bash
bash tools/run_on_pi.sh bench 1
```

Second terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 topic hz /camera/image_raw
ros2 topic echo /vision/lane --once
ros2 run rqt_image_view rqt_image_view
```

The viewer is optional (`sudo apt install ros-jazzy-rqt-image-view` if needed).
Select `/vision/overlay`, `/vision/mask` or the raw camera topic. Match camera
device, width, height and FPS to the actual driver output; the requested mode
is not proof the USB driver selected it. Defaults are 640x480 at 15 FPS.

Bench images may have `valid=true` while `metric_valid=false` and
`control_ready=false`. That is expected without a final ground mapping.
Tune ROI and threshold in `integration/vision.bench.task1.json`; keep raw,
overlay and mask examples. These settings must later be checked at the final
mount, with both lanes visible for Task 2.

The standalone bridge is also retained:

```bash
python3 camera_bridge.py --source /dev/video0
```

Use that instead of the packaged camera, never simultaneously with it.

## 6. Freeze and measure the hardware interfaces

Complete `integration/MEASUREMENTS_TEMPLATE.json` as an evidence record.
Copy actual values into BOTH `integration/system.hardware.task1.json` and
`system.hardware.task2.json`. The runtime does not read the evidence template.

| Measurement | Where it is used |
|---|---|
| Loaded wheel radius | Wheel/body conversion and encoder distance |
| Distance between wheel contact centre lines | Differential-drive yaw estimation/control |
| Encoder counts per WHEEL revolution | Correct gearbox ratio and x1/x2/x4 decoding included |
| Actual width and length | Track fit and road-boundary footprint checks |
| Base origin to front/rear extent | Correct asymmetric footprint about the axle origin |
| Front sensor X offset | Conservative obstacle clearance budget |
| Gyro Z bias and verified axes | Local orientation and heading-rate damping |
| Conservative IR trigger preview | Whether a sensor-triggered lane change is feasible |
| Final camera pose and mode | Ground mapping, visibility and frame agreement |

The base origin is the chosen `base_link` origin, normally the drive axle
midpoint. Do not assume that is the body's geometric centre. Set
`robot_length = base_to_front + base_to_rear`. Use metres and radians.
The included CAD handover gives reference dimensions, but loaded wheel scale,
sensor chip axes, encoder resolution and actual mounting still need checking.

Physical profiles contain null for unmeasured critical values and false for
verification flags. Startup is intentionally rejected until these are filled.
Keep `hardware_verified`, `sensors_verified` and `track_verified` false until
their corresponding tests below are completed; do not mark them true merely
to suppress an error message.

## 7. Implement and verify the ESP USB contract

1. Review `docs/ESP_PROTOCOL.md` together with the existing ESP firmware.
2. Either implement that exact framing/feedback schema on the ESP or adapt
   `amr_system/protocol.py` and `driver.py` to the established firmware format.
3. Firmware normalizes IR electrical polarity: boolean true means obstacle.
   Never send HIGH/LOW as a distance. Preserve `front_m=null` and
   `range_valid=false` for the digital IR input.
4. Implement independent ESP watchdog, E-stop, wheel-speed limits, signed
   cumulative encoders, fresh IMU/obstacle validity and boot/session handling.
5. Find the persistent port and run the zero-command probe:

   ```bash
   ls -l /dev/serial/by-id/
   python3 tools/esp_usb_probe.py --port /dev/serial/by-id/YOUR_DEVICE --seconds 10
   ```

6. Inspect fresh ACKs and sensor values. Rotate wheels by hand to verify signs
   and counts. Turn the stationary robot counterclockwise: gyro Z must be
   positive after the firmware axis transformation. Check clear/blocked IR
   states on the real obstacle surfaces.
7. With wheels safely raised, use the firmware team's wheel test procedure to
   verify each motor's forward direction, encoder feedback and speed PID.
   Match requested wheel rad/s to measured speed; account for gearbox ratios.
8. Test zero/disable, USB unplug, Pi/controller kill, corrupted frames, stopped
   telemetry, ESP reboot and E-stop. Measure real stopping time/distance.
   The ESP must stop independently when commands expire. Save serial traces.

No motor pins, ESP-IDF project or PID gains are fabricated in this bundle.
Those belong to the actual board/driver/encoder wiring and existing firmware.

## 8. Finish camera calibration and Ground Mapping

Stop the ROS camera launch before using standalone capture tools.

### 8.1 Intrinsic calibration

Use the same focus, resolution and camera mode intended for the robot. Collect
20-30 varied sharp chessboard views with coverage across the image. Measure
the printed square size rather than trusting printer scaling.

```bash
python3 vision.py board --out integration/calibration/chessboard_A4.svg
python3 vision.py capture --source /dev/video0 --seconds 45 --every 1 --out runs/calibration_capture
python3 vision.py calibrate --images runs/calibration_capture/ACTUAL_RUN/images --cols 9 --rows 6 --square-mm ACTUAL_MEASURED_MM --out integration/calibration/intrinsics.json
```

Replace `ACTUAL_RUN` and `ACTUAL_MEASURED_MM`. Review corner coverage, per-view
errors and corrected straight lines; an RMS number alone is insufficient.

### 8.2 Ground mapping at the FINAL rigid mount

1. Install the camera in its final position and lock the bracket/focus.
2. Capture a sharp floor image containing at least four fitting marks plus
   at least two INDEPENDENT holdout marks. Measure all ground X/Y positions
   from the chosen robot base origin. X is forward, Y is left, in metres.
3. Undistort that image with the final intrinsics:

   ```bash
   python3 workbench.py undistort --image runs/FINAL_RAW.png --intrinsics integration/calibration/intrinsics.json --out integration/calibration/floor_undistorted.png
   ```

4. Read the `intrinsics_id` from the sidecar
   `integration/calibration/floor_undistorted.png.json`. Pick correspondence
   points on the CORRECTED image, in the same order as the measured coordinates:

   ```bash
   python3 workbench.py pick --image integration/calibration/floor_undistorted.png --pixel-space undistorted --intrinsics-id ACTUAL_INTRINSICS_ID --mount-id robot_mount_A --out integration/calibration/ground_points.json
   ```

5. The picker initially records bench scope. After verifying that points were
   actually measured in robot coordinates, edit the point file to
   `scope: robot`, `frame_id: base_link`, and `mount_verified: true`.
   Keep `on_robot_validated: false` until the independent checks below pass.
6. Validate and generate the mapping:

   ```bash
   python3 workbench.py ground --points integration/calibration/ground_points.json --out integration/calibration/ground.json
   ```

7. In BOTH `integration/vision.hardware.task1.json` and task2, set matching
   `mount_id`, real ROI/threshold, `lookahead_m`, `lane_width_m` and calibration
   paths. Relative paths resolve from those vision JSON files. The default
   calibration paths already point into `integration/calibration/`.
8. With the robot stationary, verify known lateral and angular offsets against
   independent tape/protractor measurements. Use standalone `workbench.py run`
   so this phase needs no motor enable:

   ```bash
   python3 workbench.py run --source /dev/video0 --seconds 30 --config integration/vision.hardware.task1.json --save-samples --out runs/final_mapping_validation
   ```

| True arrangement | Expected sign/value for a straight lane |
|---|---|
| Robot centred and parallel | Near-zero base lateral and heading error |
| Robot 5 cm LEFT of lane centre, parallel | Lane lateral error about -0.05 m |
| Robot 5 cm RIGHT of lane centre, parallel | Lane lateral error about +0.05 m |
| Robot yawed +10 degrees left relative to lane | Lane heading error about -0.1745 rad |

The reported lateral error is at lookahead. For a yawed robot compare the
base error `lateral_error_m - lookahead_m*tan(heading_error_rad)` as well.
Do not compare a raw image angle against a physical ground angle.

9. Check independent mapping points, lane widths, both lane targets and the
   complete calibrated ROI. No extrapolation outside the measured floor area
   should be needed. Save errors and photos.
10. Only after these checks pass, set `on_robot_validated: true` in the measured
    point file, regenerate `ground.json`, and repeat the stationary check.
    Required physical outputs are `valid=true`, `metric_valid=true`,
    `control_ready=true`, scope `robot`, frame `base_link`.

Changing mount pose, focus, resolution, crop or intrinsics invalidates the
corresponding mapping. Recalibrate and retest; do not retain readiness flags.
Add measured camera/IMU/range extrinsics to the team's URDF/static TF setup.
The integrated lane geometry itself is already expressed in the measured base
frame; a guessed camera TF cannot substitute for ground calibration.

## 9. Close the software/hardware integration

1. Run the Pi tests in Section 3 and review the USB probe logs.
2. Fill measured geometry/port settings in both physical profiles and ensure
   the firmware uses the SAME wheel radius, separation and encoder resolution.
3. Verify IR preview and side-lane free space. If using the required range
   sensor for control, select `obstacle_sensor: range` and send real distance
   feedback as described in the protocol document.
4. Validate final mapping and both Task 2 lane selections. The camera must see
   enough calibrated target boundaries during the full manoeuvre; prolonged
   loss causes a stop. A wide camera image without usable floor mapping is
   insufficient.
5. Mark each configuration verification flag true only after its real checks
   pass. Keep an evidence copy of the exact JSON and firmware revision.
6. Start the physical stack DISARMED:

   ```bash
   bash tools/run_on_pi.sh hardware 1
   ```

7. Inspect `/robot/state`, `/vision/lane`, `/driver/status`, `/control/status`
   and `/control/cmd_vel`. Before enable, commands must remain zero. All source
   flags, timestamps, encoder signs and frames must match their contracts.
8. Position the robot centred/aligned at the lane start with IR clear, then
   issue one enable request. Incorrect or blocked starting conditions must
   leave the robot waiting/stopped. Keep the physical stop within reach.

## 10. Tune and validate Task 1

1. Complete wheel PID tuning first, with reliable speed tracking and braking.
2. Begin at a low, measured speed. Verify the steering sign before a long run.
3. Measure tracking at known offsets. Adjust `ky`, then `kh` and gyro damping
   `kr`, keeping saturation and acceleration limits appropriate to the motors.
4. Test loss of lane, camera disconnect, invalid timestamps, IR blockage,
   sensor failure and lost serial feedback. Verify zero commands and actual
   motor stop, not only a status message.
5. Compare odom distance over known 1 m and 10 m distances. Correct scale and
   quantify drift. The finish criterion uses local odom; it is not an external
   finish-line detector. Check that the real robot crosses the required line.
6. Run the full 10 m single lane without tape contact. Record time, tape
   contacts, lateral/heading error, sensor validity and observations.

Do not increase speed to compensate for an incorrect steering sign or sensor
scale. Gains in this source are development values, not tuned hardware gains.

## 11. Tune and validate Task 2

1. Set up two 40 cm lanes. Begin in the RIGHT lane. Place the first obstacle
   in the right lane at 4 m and the second in the left lane at 8 m, matching
   the original specification.
2. Verify a real sensor clear-to-detected transition for each obstacle under
   the actual lighting/materials. The controller must not use 4 m/8 m timers
   or position thresholds as substitutes for detection.
3. Confirm the conservative sensor-preview budget before running. The current
   check includes change length, a clearance margin, stopping allowance and
   the sensor-to-front-body offset. The digital IR bound is invalid if the
   sensor only becomes blocked after it is already too close.
4. Test one lane change at low speed. Review target identity, mapping validity,
   path error, yaw, IR state and body footprint at every stage. Camera FOV or
   an overlong invalid-observation gap may require mounting/ROI improvements
   or further tracking development; do not disable the observation watchdog.
5. Tune `change_length`, `change_speed`, controller gains and settle distance
   using measured swept-path clearance. Recalculate the preview budget after
   changes. Shortening a path can increase yaw and outer-boundary risk.
6. Test right -> left, then left -> right. Each change is counted only after
   pose convergence and fresh visual target-lane confirmation.
7. Run the complete course and verify exactly two successful changes, no
   collision, no outer-boundary violation and return to the right lane.
8. Test missing detections, false IR triggers, sensor stuck blocked/clear,
   target-lane loss and serial failures. A single digital input cannot fully
   diagnose a disconnected or stuck-clear wire; verify firmware diagnostics
   and the additional required sensing rather than claiming that coverage.

There is no side-obstacle map in this implementation. Its planned adjacent
lane assumes the specified controlled track and verified free swept corridor.
General obstacle avoidance in arbitrary traffic requires additional sensing
and planning beyond these straight-course tasks.

## 12. Capture evidence and measure performance

With the physical stack running, create a unique directory per run and record:

```bash
mkdir -p evidence
ros2 bag record -o evidence/TASK1_RUN1 /vision/lane /vision/target_lane /vision/tracking_hint /robot/state /odom /imu/data_raw /sensors/front_ir /control/cmd_vel /control/status /driver/status /tf
```

Add `/sensors/front_range` when a real range source exists. Record raw camera
images separately or add `/camera/image_raw` if the Pi/disk can sustain the
load; measure the effect on deadlines. Video alone does not establish ROS
latency or metric accuracy. Preserve firmware revision, calibration files,
configuration, raw logs and independent ground measurements for each run.

Use `evidence/RUN_RESULTS_TEMPLATE.csv` to record task, run number, success,
time, tape contacts, collisions, maximum lateral error and notes. Obtain three
real runs per task as required; the course takes the best time with at most
five minutes between runs. Report failures honestly. Software-peer times are
not competition or hardware performance measurements.

## 13. Preserve the simulation deliverable

The software peer in this ZIP is for development only. It does not replace
the required full ROS2 simulation of the vehicle, camera perception, obstacle
detection, IMU/localization and motion control. Include Makarios's actual ROS2
workspace, worlds, models, controllers, launch/configuration and run evidence
with the final submission. Review its interfaces against this hardware stack.
MATLAB/Simulink is optional bonus work according to the original description.

Reusing the simulation controller is useful, but this new hardware controller
has its own validation obligations. Explain both implementations and their
differences in the report. The included CAD/Gazebo handover explicitly says
its Gazebo runtime was unvalidated; do not present that archive as successful
simulation evidence.

## 14. Final submission checklist

- [ ] Camera, IMU, wheel encoders and the required ultrasonic/LiDAR installed
      and used, or a documented instructor-approved sensor exception.
- [ ] Physical robot fits the lane/platform constraints.
- [ ] Real Task 1 and Task 2 complete with recorded results.
- [ ] Detection-triggered Task 2 code can be explained and demonstrated.
- [ ] Pi build, ROS graph and physical failure/stopping tests recorded.
- [ ] Final measured calibration, geometry, controller profiles and firmware
      included; no template nulls passed off as measurements.
- [ ] Full successful ROS2 simulation files and evidence included separately.
- [ ] Technical report covers robot design, architecture, mathematical model,
      simulation, perception, state estimation, control, ROS2 implementation,
      experimental results, performance, discussion and conclusions.
- [ ] Organized runnable source, README, launch files and dependencies included.
- [ ] Team responsibility sheet describes actual subsystem/code contributions.
- [ ] A 5-10 minute video shows the robot, simulation, ROS2 architecture,
      hardware, both real tasks and observations/conclusions.
- [ ] Repository remains private until the deadline, becomes public at
      submission, and its public link is included in the report as specified.
- [ ] Final report, video, source, simulation and responsibility sheet are
      submitted in Week 15 according to the actual course deadline.

No final report, hardware video or simulation evidence has been invented in
this ZIP. The package supplies the software and a concrete route to those
remaining physical and submission deliverables.

## 15. Troubleshooting and which file to change

| Symptom/change | First action/file |
|---|---|
| Camera busy or missing | Stop competing node; edit `camera.source` in system profile |
| Pixel lane valid, no metric output | Finish `integration/calibration/` and vision profile |
| Mapping identifiers/resolution mismatch | Rebuild mapping from the exact undistorted camera mode |
| Physical startup says measurement required | Fill real geometry/preview values, not mock examples |
| IR preview too short | Improve sensing or redesign/validate the manoeuvre; retain the gate |
| No valid USB feedback | Compare firmware with `docs/ESP_PROTOCOL.md`; run the disabled probe |
| Wrong wheel direction/scale | Firmware encoder/motor sign and measured wheel constants |
| `initial_target_not_acquired` | Check Task 2 three-boundary startup and fresh tracking hints |
| `lane_identity_lost_during_change` | Check mapping area, target FOV, hint drift and source latency |
| `outer_road_footprint_margin_exceeded` | Check body extents, heading, path length and true swept clearance |
| Fault after USB/ESP restart | Diagnose, disable, then restart stack; driver fault is latched |
| Change controller algorithm | `ros2_ws/src/amr_system/amr_system/control.py`, rebuild and retest |
| Change serial protocol | `protocol.py`, `driver.py` and ESP firmware together |
| Change lane-pair selection | `amr_vision/core.py` and tracked-vision regression tests |

JSON profile/calibration edits are loaded at node start and normally need a
restart. Source/message/launch changes need a new colcon build and sourcing
the resulting workspace. Run from `integration/` profiles, not a stale copy
in an old install directory.
