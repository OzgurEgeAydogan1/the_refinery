// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#include "rclcpp/rclcpp.hpp"
#include "robot_hw/RobotHWLoop.h"
#include "robot_hw/PointfootHW.h"
#include "limxsdk/pointfoot.h"

// Main function
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  std::string robot_ip = "127.0.0.1"; // Default robot IP address
  if (argc > 1) {
    robot_ip = argv[1]; // Use command-line argument as robot IP address if provided
  }

  // Initialize PointFoot instance with robot IP
  if (!limxsdk::PointFoot::getInstance()->init(robot_ip)) {
    RCLCPP_ERROR(rclcpp::get_logger("pointfoot_hw"), "Failed to connect to the robot: %s", robot_ip.c_str());
    abort();
  } else {
    RCLCPP_WARN(rclcpp::get_logger("pointfoot_hw"), "Connected to the robot: %s", robot_ip.c_str());
  }

  try {
    auto nh = std::make_shared<rclcpp::Node>("pointfoot_hw");

    // Create and initialize PointfootHW instance
    hw->init(nh);

    // Create and initialize RobotHWLoop instance
    hw::RobotHWLoop loop(nh, robot_hw_nh, hw);
    loop.StartControlLoop(robot_hw_nh);

    // Check if Gazebo should be used
    nh->declare_parameter<bool>("use_gazebo", false);
    bool use_gazebo = nh->get_parameter("use_gazebo").as_bool();

    // If Gazebo is being used, start the Biped controller in a detached thread
    if (use_gazebo) {
      std::thread controller_thread([hw]() {
        std::this_thread::sleep_for(std::chrono::nanoseconds(static_cast<int64_t>(3.0 * 1e9)));
        hw->startBipedController();
      });
      controller_thread.detach();
    }

    // Start ROS event loop
    rclcpp::spin(nh);
    rclcpp::shutdown();
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("pointfoot_hw"), "Error in the hardware interface: %s", e.what());
    return 1;
  }

  return 0;
}
