cmake_minimum_required(VERSION 3.8)
project(quadruped_hardware_interface)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(quadruped_interfaces REQUIRED)

add_library(quadruped_hardware_interface SHARED
  src/dingo_x_hardware_interface.cpp
)

target_include_directories(quadruped_hardware_interface PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(quadruped_hardware_interface PUBLIC cxx_std_17)

ament_target_dependencies(quadruped_hardware_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  quadruped_interfaces
)

pluginlib_export_plugin_description_file(
  hardware_interface
  quadruped_hardware_interface.xml
)

install(
  TARGETS quadruped_hardware_interface
  EXPORT export_quadruped_hardware_interface
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES quadruped_hardware_interface.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_hardware_interface
    test/test_hardware_interface.cpp
  )

  if(TARGET test_hardware_interface)
    target_include_directories(test_hardware_interface PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_link_libraries(test_hardware_interface
      quadruped_hardware_interface
    )
    ament_target_dependencies(test_hardware_interface
      hardware_interface
      pluginlib
      rclcpp
      rclcpp_lifecycle
      quadruped_interfaces
    )
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(quadruped_hardware_interface)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  quadruped_interfaces
)

ament_package()
