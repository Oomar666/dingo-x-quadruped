cmake_minimum_required(VERSION 3.8)
project(quadruped_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    urdf
    meshes
    launch
    rviz
    config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/align_meshes_rep103.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

ament_package()
