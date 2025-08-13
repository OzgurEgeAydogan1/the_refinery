cmake_minimum_required(VERSION 3.10)
project(wf_tron)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(gz_ros2_control REQUIRED)
find_package(pluginlib REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(controller_manager REQUIRED)

find_package(gz_sim_vendor REQUIRED)   # Vendor package
find_package(gz-sim REQUIRED)          # The actual Gazebo Sim library

# --- OEM SDK paths ---
include_directories(/opt/limxsdk/include)
link_directories(/opt/limxsdk/lib)

# declare cpp library (tron_hardware_sim_plugins)
add_library(tron_hardware_sim_plugins src/tron_gz_system.cpp)
add_library(wf_tron::tron_hardware_sim_plugins ALIAS tron_hardware_sim_plugins)
target_compile_features(tron_hardware_sim_plugins PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_include_directories(tron_hardware_sim_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(tron_hardware_sim_plugins
  hardware_interface
  rclcpp
  realtime_tools
)
target_link_libraries(tron_hardware_sim_plugins
  gz-sim::gz-sim
  pointfoot_sdk_sim            # <-- OEM SDK simulation library
)
set_target_properties(tron_hardware_sim_plugins PROPERTIES
  BUILD_RPATH "/opt/limxsdk/lib"
  INSTALL_RPATH "/opt/limxsdk/lib"
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(tron_hardware_sim_plugins PRIVATE "WF_TRON_BUILDING_LIBRARY")

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(
  TARGETS tron_hardware_sim_plugins
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  launch
  description
  config
  worlds
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  # Uncomment when enabling linting
  # find_package(ament_lint_auto REQUIRED)

  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)

  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)

  # Uncomment when enabling linting
  # ament_lint_auto_find_test_dependencies()

  # Add test executable
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_tron_gz_system test/test_tron_gz_system.cpp)
  target_include_directories(test_tron_gz_system PRIVATE include)
  target_link_libraries(test_tron_gz_system
    wf_tron::tron_hardware_sim_plugins
  )
endif()

ament_export_include_directories(
  "include/${PROJECT_NAME}"
)
ament_export_libraries(
  tron_hardware_sim_plugins
)
ament_export_targets(
  export_${PROJECT_NAME}
)

pluginlib_export_plugin_description_file(gz_ros2_control tron_hardware_sim_plugins.xml)

# Add executable for pointfoot_node
add_executable(pointfoot_node
  pointfoot_node/src/pointfootNode.cpp
  pointfoot_node/src/PointfootHW.cpp
  pointfoot_node/src/RobotHW.cpp
  pointfoot_node/src/RobotHWLoop.cpp
)

# Include directories for pointfoot_node executable
target_include_directories(pointfoot_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/pointfoot_node
  ${CMAKE_CURRENT_SOURCE_DIR}/include  # if needed for common headers
)

# Link against dependencies
ament_target_dependencies(pointfoot_node
  rclcpp
  hardware_interface
  realtime_tools
  pluginlib
  controller_manager
)

# target_link_libraries(pointfoot_node
#   # add other libs like pointfoot_sdk_lowlevel or sim if needed
# )

# Install executable
install(TARGETS pointfoot_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)


ament_package()
