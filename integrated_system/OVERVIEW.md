# Integrated system (final robot code)

This folder is the complete code that ran on the robot: Raspberry Pi 4 + ROS 2 Jazzy + ESP32.
It is kept as one folder because the run scripts use paths relative to it.
On the Pi it lives at `~/Downloads/AMR_Integrated_System`.

## Where each part is

| Part | Files |
| --- | --- |
| Computer vision (lane detection) | `ros2_ws/src/amr_vision/` (`core.py` segmentation and lane fit, `geometry.py` ground mapping, `ros_node.py`), `vision.py`, `integration/vision.hardware.task*.json` |
| Camera calibration | `start_cal2.py` (pitch, scale, ROI, camera offsets), `auto_cal.py` (camera tilt correction), `integration/calibration/ground.json` |
| High-level control | `ros2_ws/src/amr_system/amr_system/control.py`: state machine (WAITING, ACQUIRE, FOLLOW, FINISH, CHANGE, SETTLE, COMPLETE), lane following, lane changes, end of lane |
| Odometry | `ros2_ws/src/amr_system/amr_system/odometry.py`: encoders + gyro heading |
| Pi to ESP link | `ros2_ws/src/amr_system/amr_system/driver.py`, `protocol.py`, `docs/ESP_PROTOCOL.md` |
| Low-level control (wheel PID) | `esp32/amr_esp_driver.ino`: (v, w) to wheel speeds, wheel PID (Kp 0.15, Ki 1.0, Kd 0), L298N, encoders, MPU6050, HC-SR04, 200 ms watchdog |
| ROS 2 messages | `ros2_ws/src/amr_robot_msgs/`, `ros2_ws/src/amr_vision_msgs/` |
| Launch | `ros2_ws/src/amr_system/launch/system.launch.py`, `restart_amr.sh`, `tools/run_on_pi.sh` |
| Task settings | `integration/system.hardware.task1.json`, `integration/system.hardware.task2.json`, speed profiles in `integration/final_cal/` (`set_speed.sh`) |
| Hardware tests | `motor_test.sh`, `enc_test.sh`, `tests/`, `validation/` |
| Run recording and replay | `t1_record.py`, `rec_frames.py`, `replay.py`, `live_view.sh` |

## Running on the Pi

```bash
cd ~/Downloads/AMR_Integrated_System
bash tools/build_on_pi.sh      # first time only
bash run1.sh                   # Task 1: one lane, 10 m
bash run2.sh                   # Task 2: two lanes, lane change at each obstacle
```

Live camera view: `bash live_view.sh`, then open `http://<pi-address>:8080`.

More detail: `README.md`, `INTEGRATION_AND_DELIVERY_GUIDE_EN.md`, `COMMANDS_AR.md`, `ROS_INTERFACE.md`.
