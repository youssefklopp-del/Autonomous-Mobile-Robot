cmake_minimum_required(VERSION 3.8)
project(amr_obstacle_avoidance)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS
    scripts/task2_lane_vision.py
    scripts/task2_controller.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()