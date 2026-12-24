cmake_minimum_required(VERSION 3.8)
project(quadruped_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

set(msg_files
  "msg/FootTargets.msg"
  "msg/FootContacts.msg"
  "msg/BodyPoseCmd.msg"
  "msg/GaitState.msg"
  "msg/BalanceStatus.msg"
  "msg/ServoTelemetry.msg"
)

set(srv_files
  "srv/SetGait.srv"
  "srv/SetStabilization.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
