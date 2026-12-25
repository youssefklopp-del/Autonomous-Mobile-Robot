> Baseline Workbench reference. For the integrated version, use `INTEGRATION_AND_DELIVERY_GUIDE_EN.md`, `docs/ROS_INTERFACE_INTEGRATED.md` and `validation/VALIDATION_REPORT.md`.

# Executed validation and remaining checks

Date: 2026-12-13. Version: 0.3.0. Intended target: Ubuntu 24.04 / ROS 2 Jazzy on the user's Pi 4 with a USB webcam.

## Executed here

Host: Windows, Python 3.11, isolated OpenCV 5.0.0 runtime. This is not the Pi's OpenCV/CPU environment.

| Check | Observed result | What it establishes |
|---|---|---|
| `python -B -m unittest -v test_workbench test_vision` | 35 tests passed | Synthetic geometry, validity behavior, calibration helper, timestamp guards, mapping consistency and static package checks |
| New demo and labeled evaluation | 11 cases: 8 true valid, 3 true invalid, 0 false valid, 0 missed valid | Agreement with these hand-authored synthetic cases only |
| Known synthetic homography | 0.4 m lane width recovered; meter outputs carry synthetic scope | Arithmetic and frame/scope checks; no real calibration claim |
| Reprocess user's 640x480 uploaded overlay | Valid image-space detection at ROI 0.38-0.53, offset about +5.75 px; metric_valid/control_ready false | Regression check on one already annotated image from the temporary scene; not a raw dataset evaluation |
| CLI playback of a generated 3-frame MJPEG AVI | 3 frames, 2 valid/metric synthetic frames, 1 invalid | File-source acquisition and output logging through the CLI |
| Undistort CLI with identity synthetic intrinsics | Same-size unchanged image; matching calibration ID in sidecar | Command wiring and remapping convention |
| Ground CLI | Rebuild succeeds for synthetic correspondences; null measurement template rejected | Measured-input validation path |
| CLI input rejection | Missing source, non-finite duration and empty dataset fail with nonzero status | No successful result fabricated for missing inputs |
| Python/XML and ROS message field checks | Passed | Syntax and field consistency; not compilation or DDS execution |

The near-zero pixel residual in the synthetic evaluation is expected for exact generated straight lines. It is not real-camera accuracy. Meter/heading evaluation labels in the example CSV are deliberately blank; the report does not invent physical ground truth.

## Not executed here

- `colcon build` and generated interface imports on Ubuntu/Jazzy. ROS 2 is unavailable on this Windows host; WSL access was unavailable.
- `tools/ros_smoke.py`: supplied for execution on the Pi after building. Its synthetic ROS phases check valid output, missing lanes, stale images, disconnect timeout and requested pair selection.
- USB camera acquisition through the new workbench or new ROS adapter on the physical Pi. The user's prior capture verified camera operation with the Starter, not this implementation.
- GUI point picking, real chessboard measurements, real held-out ground measurements, TF/mount measurements and motor/controller integration.
- Performance under the Pi's full ROS load, end-to-end image latency, Gazebo runtime, full-course success and real lane-change identity.

## Target commands

Run `bash tools/check_on_pi.sh` for standalone checks, or `bash tools/check_on_pi.sh --ros-build` once Jazzy dependencies are installed. This script installs nothing and opens no USB camera. It builds only the two new packages inside the bundled workspace. See README_AR.md for actual-camera commands and FINAL_INTEGRATION_AR.md for final vehicle work.

All templates with null values require measurement. Changing flags, ROI or mount IDs does not constitute a measured calibration. The baseline fits local straight boundaries; sharp bends/intersections and lane identity during switching need additional real-data validation and potentially algorithm changes.

## Primary references used while preparing the implementation

- ROS image timestamp and optical frame contract: https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Image.msg
- ROS Python timer clock argument: https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/node.py
- USB camera driver parameters and formats: https://github.com/ros-drivers/usb_cam
- OpenCV intrinsic calibration, undistortion and planar homographies: https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html

These references describe APIs/conventions. They do not certify the new package's runtime on the user's target.
