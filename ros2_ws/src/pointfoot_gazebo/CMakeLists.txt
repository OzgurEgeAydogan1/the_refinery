cmake_minimum_required(VERSION 3.10)
project(pointfoot_gazebo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Find ament and dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ros2_control REQUIRED)
find_package(ros_gz_sim REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(pointfoot_sdk_sim REQUIRED)

# No more gazebo_dev; for Gazebo Ionic, link to gz-sim
find_package(gz-sim9 REQUIRED)

# Include directories
include_directories(
    include
    ${gz-sim_INCLUDE_DIRS}
)

# Create library
add_library(pointfoot_hw_sim SHARED
    src/PointFootHWSim.cpp
)

ament_target_dependencies(pointfoot_hw_sim
    rclcpp
    ros_gz_sim
    hardware_interface
    realtime_tools
    pointfoot_sdk_sim
    gz-sim9
)

target_link_libraries(pointfoot_hw_sim
    ${gz-sim_LIBRARIES}
)

# Install library
install(TARGETS pointfoot_hw_sim
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

# Install headers
install(DIRECTORY include/${PROJECT_NAME}/
    DESTINATION include/${PROJECT_NAME}
)

# Install plugin XML
install(FILES pointfoot_hw_sim_plugins.xml
    DESTINATION share/${PROJECT_NAME}
)

# Install other resources
install(DIRECTORY config launch worlds models urdf
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
