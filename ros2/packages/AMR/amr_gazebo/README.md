# AMR Gazebo Harmonic simulation

ROS 2 Jazzy and Gazebo Harmonic simulate differential drive, front camera,
IMU, wheel odometry and an ideal front ultrasonic sensor.

## Ultrasonic model

The 45 mm wide, 22 mm high twin-transducer board is centred on the front panel.
Its measurement origin is x=0.215 m, y=0, z=-0.001 m relative to base_link.
The module points 8 degrees upward so that its 15-degree cone clears the floor
at the low front mounting position. The frame is ultrasonic_link, with +X along
the measurement direction. The module mass is 0.028 kg.

amr_description/config/ultrasonic.yaml is shared by Xacro and the sensor node.
Defaults are 0.03 to 2.0 m, a full cone angle of 15 degrees and a 20 Hz update
rate. These are generic simulation choices, pending the actual hardware model.

Gazebo GPU rays sample a 31 by 15 angular grid. The ultrasonic_simulator node
keeps the circular cone and publishes the nearest first echo as one
sensor_msgs/msg/Range with radiation_type=ULTRASOUND. No direction to the target
is exposed to the controller. Internally, /ultrasonic/echo/points is transported
as PointCloud2. The controller and RViz use /ultrasonic/range.

A finite range is the distance in metres from the measurement origin. Positive
infinity means no return inside the configured range, negative infinity means
a target closer than the minimum range, and NaN means invalid data. Task 2 stops
for a below-minimum echo or invalid/stale input. RViz draws a translucent cone
for a finite return and hides it for a clear/no-return reading.

The physical ranging principle is d=c*t_echo/2, with nominal c about 343 m/s.
This ideal model computes the geometric distance directly. It omits propagation
latency, surface-dependent reflection, multipath and sensor noise.

Task 2 keeps its existing obstacle trigger at 0.76 m and path/finish logic.
The wider sensing field and changed measurement origin require an Ubuntu run
to confirm both obstacle manoeuvres.

## Build and launch

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select amr_description amr_gazebo amr_lane_following amr_obstacle_avoidance
source install/setup.bash
ros2 launch amr_lane_following task1.launch.py
```

Stop the first run before launching Task 2.

```bash
ros2 launch amr_obstacle_avoidance task2.launch.py
```

Check the sensor while a task is running.

```bash
ros2 topic echo /ultrasonic/range --once
ros2 topic hz /ultrasonic/range
rqt_graph
```

## Validation status

The delivered files have offline syntax, model-reference and sensor-logic
checks. Full ROS/Gazebo rendering, collision-free manoeuvres, ground clearance
and finish behaviour must be confirmed on the Ubuntu simulation machine.
