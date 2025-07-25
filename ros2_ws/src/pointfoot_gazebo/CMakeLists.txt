cmake_minimum_required(VERSION 3.10)
project(pointfoot_gazebo)

## Compile as C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(urdf REQUIRED)

## Include directories
include_directories(
  include
  /opt/limxsdk/include
)

## Library: pointfoot_gazebo
add_library(${PROJECT_NAME} SHARED
  src/pointfoot_hardware.cpp
)

## Link libraries
target_link_libraries(${PROJECT_NAME}
  PUBLIC
    /opt/limxsdk/lib/libpointfoot_sdk_lowlevel.so
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    hardware_interface::hardware_interface
    pluginlib::pluginlib
    urdf::urdf
)

## Export plugin description
pluginlib_export_plugin_description_file(hardware_interface pointfoot_hardware_plugin.xml)

## Install
install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

## Export dependencies
ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
  urdf
)
ament_export_include_directories(include /opt/limxsdk/include)
ament_export_libraries(${PROJECT_NAME})

ament_package()
