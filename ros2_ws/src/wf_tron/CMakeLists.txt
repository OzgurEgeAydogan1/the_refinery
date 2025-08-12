cmake_minimum_required(VERSION 3.10)
project(wf_tron LANGUAGES CXX)

# find dependencies
find_package(ament_cmake REQUIRED)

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
endif()

add_library(tron_hardware_sim_plugins SHARED
  src/tron_gz_system.cpp
)
target_link_libraries(tron_hardware_sim_plugins
PUBLIC
  gz-sim::gz-sim
  hardware_interface::mock_components
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
)

## Install
install(TARGETS
  tron_hardware_sim_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  include/
  DESTINATION include
)

# Testing and linting
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}-system gz_hardware_plugins)

# Install directories
install(TARGETS ${PROJECT_NAME}-system
  DESTINATION lib
)

pluginlib_export_plugin_description_file(gz_ros2_control gz_hardware_plugins.xml)

ament_package()
