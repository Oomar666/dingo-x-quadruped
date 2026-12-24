cmake_minimum_required(VERSION 3.8)
project(quadruped_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    worlds
    config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/push_disturbance_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
