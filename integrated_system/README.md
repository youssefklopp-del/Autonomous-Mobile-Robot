# AMR Integrated System

An integrated source bundle for Ubuntu 24.04 / Raspberry Pi / ROS 2 Jazzy.
Start with **[INTEGRATION_AND_DELIVERY_GUIDE_EN.md](INTEGRATION_AND_DELIVERY_GUIDE_EN.md)**.

It combines the existing Vision Workbench, an OpenCV camera bridge, a task
supervisor and continuous motion controller, encoder/IMU odometry, a USB serial
ESP driver, a software-only ESP peer, profiles, tests and handover instructions.

The confirmed obstacle input is **digital IR HIGH/LOW**. The driver carries a
boolean obstacle observation, not an invented distance. IR electrical polarity
is normalized in ESP firmware. Hardware profiles require measured detection
preview and vehicle dimensions; no example value is a physical calibration.

The original assignment additionally requires **ultrasonic or LiDAR**. Resolve
that sensor requirement before final submission; IR alone is not that sensor.

## Quick start

From the extracted root on the Pi, with ROS 2 Jazzy already installed:

```bash
bash tools/build_on_pi.sh
bash tools/ros_acceptance.sh
bash tools/run_on_pi.sh mock 2
```

In a second terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 topic echo /driver/status --once
ros2 topic pub --once /system/enable std_msgs/msg/Bool '{data: true}'
ros2 topic echo /control/status
```

Stop:

```bash
ros2 topic pub --once /system/enable std_msgs/msg/Bool '{data: false}'
```

`mock` uses synthetic observations and never opens a physical serial port.
`bench` uses the real camera with a software peer; it does not authorize motors.
`hardware` uses USB serial and refuses unmeasured physical profiles.

## Included source

| Path | Purpose |
|---|---|
| `ros2_ws/src/amr_vision` | Existing vision plus pose-guided lane selection |
| `ros2_ws/src/amr_vision_msgs` | Existing `LaneEstimate` contract |
| `ros2_ws/src/amr_system` | Packaged camera, control, state estimation and driver |
| `ros2_ws/src/amr_robot_msgs` | Timestamped robot feedback contract |
| `integration/` | Editable runtime profiles and calibration location |
| `camera_bridge.py` | Standalone original camera bridge |
| `tools/` | Pi build/run, offline demo, serial probe and ROS acceptance |
| `tests/` | Behavior, failure and lane-identity tests |
| `validation/` | Actual host results; target checks clearly marked pending |
| `references/` | Original course description and CAD/ROS handover |

The legacy Arabic Workbench documents and examples are retained for reference;
this English guide and the new interface/protocol documents describe this
integrated version. Existing simulation work remains a separate required
deliverable. The software peer is a development test, not Gazebo validation.

## Validation status

See `validation/VALIDATION_REPORT.md`. Core Python behavior is checked on the
Windows host. A target Pi colcon build, ROS graph acceptance, OpenCV regression,
real camera and physical motor runs remain required. The new firmware protocol
is proposed and has not been matched against Basyouni's firmware.
