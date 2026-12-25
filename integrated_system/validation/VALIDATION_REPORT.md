# Validation report

Validated on the Windows development host on 17 December 2026.

| Check | Actual result |
|---|---|
| Python source syntax, XML manifests and JSON profiles | Passed |
| Core behavior tests | 16 passed |
| Tracked-image tests | 3 skipped: OpenCV unavailable |
| Task 1 software closed loop | COMPLETE, no lane changes |
| Task 2 software closed loop | COMPLETE, exactly two sensor-triggered changes |
| Changed obstacle positions | Trigger locations change with observations |
| No obstacles in Task 2 | No lane changes; refuses to call task successful |
| Feedback loss/reboot/E-stop/vision loss | Fault with zero command |
| CRC, fragmentation, replay, oversize, finite values | Covered by passing tests |
| Digital IR distance handling | null front_m, false range_valid; invented distance rejected |
| Physical configuration and actuation gates | Covered by passing tests |
| Pi colcon build / generated ROS interfaces | NOT RUN here; requires target |
| ROS graph acceptance / QoS / timing | NOT RUN here; requires Jazzy |
| Existing OpenCV vision/calibration regression | NOT RUN here; requires target dependencies |
| Real USB camera / ESP / motors | NOT TESTED |
| Firmware protocol compatibility | UNKNOWN; firmware source not provided |
| Final metric mapping / motor PID / gains / clearance | PHYSICAL MEASUREMENTS REQUIRED |

The software closed loop uses synthetic lane observations and a simple motor
plant, including an explicitly simulated IR preview of 1.10 m. This does not
measure the real IR sensor or demonstrate camera vision, Gazebo, collision
clearance or real completion time. Point-centre obstacle distances in the raw
JSON are not swept-body collision certification. No host test certifies a
physical robot. No pending check is counted as passed.

Machine-readable results: `HOST_VALIDATION.json`. Detailed test log:
`host_tests.txt`. Raw synthetic traces: `offline/task1_trace.csv` and task2.
Target-side ROS logs will be created by `bash tools/ros_acceptance.sh`.

Run on the Pi from this package root:

```bash
bash tools/build_on_pi.sh
bash tools/ros_acceptance.sh
```

The original Workbench validation documents describe the pre-integration
baseline. This report describes the new integrated source and its limits.
