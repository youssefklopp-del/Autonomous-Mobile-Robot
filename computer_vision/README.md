# Computer vision

Owners: Bola and Michael.

Store perception source, camera calibration, inference configuration, and evaluation procedures here. Document camera frames, output messages, confidence thresholds, latency, and dependencies. Keep large datasets and trained weights outside Git; record their source and version.

## Code

The lane detection used on the robot is in [integrated_system/ros2_ws/src/amr_vision](../integrated_system/ros2_ws/src/amr_vision) (`core.py`, `geometry.py`, `ros_node.py`).
Camera calibration: [start_cal2.py](../integrated_system/start_cal2.py) and [auto_cal.py](../integrated_system/auto_cal.py). Settings: `integrated_system/integration/vision.hardware.task*.json`.
