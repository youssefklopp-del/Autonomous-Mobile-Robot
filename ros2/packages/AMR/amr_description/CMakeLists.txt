cmake_minimum_required(VERSION 3.8)
project(amr_description)

# Build system
find_package(ament_cmake REQUIRED)

# Install the robot model, launch files, and RViz configuration.
install(
  DIRECTORY
    launch
    meshes
    urdf
    config
  DESTINATION share/${PROJECT_NAME}
)

# Make the standalone wheel-state publisher available to ros2 launch.
install(
  PROGRAMS scripts/zero_joint_state_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()