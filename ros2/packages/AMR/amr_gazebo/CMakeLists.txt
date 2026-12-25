cmake_minimum_required(VERSION 3.8)
project(amr_gazebo)

# Build system
find_package(ament_cmake REQUIRED)

# Install Gazebo launch files, worlds, simulation Xacro files, and configuration.
install(
  DIRECTORY
    launch
    worlds
    urdf
    config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/ultrasonic_simulator.py
  scripts/simulation_noise.py
  scripts/ekf_inputs.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
