cmake_minimum_required(VERSION 3.10)
project(rr_tron_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(angles REQUIRED)
find_package(gz_ros2_control REQUIRED)

# Find ONNX Runtime
find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h PATHS /usr/local/include/onnxruntime /usr/include/onnxruntime)
find_library(ONNXRUNTIME_LIB onnxruntime PATHS /usr/local/lib /usr/lib)

find_package(gz_sim_vendor REQUIRED)   # Vendor package
find_package(gz-sim REQUIRED)          # The actual Gazebo Sim library

# --- OEM SDK paths ---
include_directories(/opt/limxsdk/include)
link_directories(/opt/limxsdk/lib)

# declare cpp library (tron_hardware_sim_plugins)
add_library(tron_hardware_sim_plugins src/tron_gz_system.cpp)
add_library(rr_tron_sim::tron_hardware_sim_plugins ALIAS tron_hardware_sim_plugins)
target_compile_features(tron_hardware_sim_plugins PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_include_directories(tron_hardware_sim_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(tron_hardware_sim_plugins
  hardware_interface
  rclcpp
)
target_link_libraries(tron_hardware_sim_plugins
  gz-sim::gz-sim
  pointfoot_sdk_sim            # <-- OEM SDK simulation library
)
set_target_properties(tron_hardware_sim_plugins PROPERTIES
  BUILD_RPATH "/opt/limxsdk/lib"
  INSTALL_RPATH "/opt/limxsdk/lib"
)

# declare cpp library (tron_controllers)
add_library(tron_controllers 
  src/ControllerBase.cpp
  src/WheelfootController.cpp
)
add_library(rr_tron_sim::tron_controllers ALIAS tron_controllers)
target_compile_features(tron_controllers PUBLIC c_std_99 cxx_std_17)
target_include_directories(tron_controllers PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${ONNXRUNTIME_INCLUDE_DIR}
)
ament_target_dependencies(tron_controllers
  rclcpp
  rclcpp_lifecycle
  controller_interface
  hardware_interface
  pluginlib
  geometry_msgs
  std_msgs
  lifecycle_msgs
  Eigen3
  angles
)
target_link_libraries(tron_controllers
  Eigen3::Eigen
  pointfoot_sdk_sim
  ${ONNXRUNTIME_LIB}
)
set_target_properties(tron_controllers PROPERTIES
  BUILD_RPATH "/opt/limxsdk/lib"
  INSTALL_RPATH "/opt/limxsdk/lib"
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(tron_hardware_sim_plugins PRIVATE "rr_tron_sim_BUILDING_LIBRARY")

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)
install(
  TARGETS tron_hardware_sim_plugins tron_controllers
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

install(FILES
  tron_controllers.xml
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
endif()

ament_export_include_directories(
  "include/${PROJECT_NAME}"
)
ament_export_libraries(
  tron_hardware_sim_plugins
  tron_controllers
)
ament_export_targets(
  export_${PROJECT_NAME}
)

pluginlib_export_plugin_description_file(gz_ros2_control tron_hardware_sim_plugins.xml)
pluginlib_export_plugin_description_file(controller_interface tron_controllers.xml)

ament_package()
