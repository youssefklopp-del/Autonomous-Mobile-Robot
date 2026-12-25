# High-level control

Owner: Makarios.

Store mission logic, state machines, planning and navigation algorithms here. ROS2 navigation packages and integration belong under ros2/packages. Define goals, obstacle handling, recovery behavior, and interfaces to low-level control and perception.

## Code

The task controller used on the robot is [control.py](../integrated_system/ros2_ws/src/amr_system/amr_system/control.py): lane following, lane changes at obstacles and the end of the lane.
Task settings: `integrated_system/integration/system.hardware.task1.json` and `task2.json`.
