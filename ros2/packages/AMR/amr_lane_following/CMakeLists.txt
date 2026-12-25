cmake_minimum_required(VERSION 3.8)
project(amr_lane_following)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS
    scripts/lane_detection.py
    scripts/lane_controller.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()