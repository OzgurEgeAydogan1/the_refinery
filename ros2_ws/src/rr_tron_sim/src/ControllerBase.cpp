// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#include "rr_tron_sim/ControllerBase.h"
#include "pluginlib/class_list_macros.hpp"
#include <std_msgs/msg/float32_multi_array.hpp>

namespace robot_controller {

controller_interface::InterfaceConfiguration ControllerBase::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  
  for (const auto& joint_name : jointNames_) {
    config.names.push_back(joint_name + "/position");
    config.names.push_back(joint_name + "/velocity");
    config.names.push_back(joint_name + "/effort");
  }
  
  return config;
}

controller_interface::InterfaceConfiguration ControllerBase::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  
  for (const auto& joint_name : jointNames_) {
    config.names.push_back(joint_name + "/position");
    config.names.push_back(joint_name + "/velocity");
    config.names.push_back(joint_name + "/effort");
  }
  
  // Add IMU interfaces
  config.names.push_back("imu_sensor/orientation.x");
  config.names.push_back("imu_sensor/orientation.y");
  config.names.push_back("imu_sensor/orientation.z");
  config.names.push_back("imu_sensor/orientation.w");
  config.names.push_back("imu_sensor/angular_velocity.x");
  config.names.push_back("imu_sensor/angular_velocity.y");
  config.names.push_back("imu_sensor/angular_velocity.z");
  config.names.push_back("imu_sensor/linear_acceleration.x");
  config.names.push_back("imu_sensor/linear_acceleration.y");
  config.names.push_back("imu_sensor/linear_acceleration.z");
  
  return config;
}

controller_interface::CallbackReturn ControllerBase::on_init() {
  // Retrieve the robot type from the environment variable "ROBOT_TYPE"
  const char* value = ::getenv("ROBOT_TYPE");
  if (value && strlen(value) > 0) {
    robot_type_ = std::string(value);
  } else {
    RCLCPP_ERROR(get_node()->get_logger(), "Error: Please set the ROBOT_TYPE using 'export ROBOT_TYPE=<robot_type>'.");
    return controller_interface::CallbackReturn::ERROR;
  }
  
  // sim-gym compatibility
  const char* rl_value = ::getenv("RL_TYPE");
  if (rl_value && strlen(rl_value) > 0) {
    rl_type_ = std::string(rl_value);
  } else {
    RCLCPP_ERROR(get_node()->get_logger(), "Error: Please set the RL_TYPE using 'export RL_TYPE=<isaacgym/isaaclab>'.");
    return controller_interface::CallbackReturn::ERROR;
  }
  
  if (rl_type_ != "isaacgym" && rl_type_ != "isaaclab") {
    RCLCPP_ERROR(get_node()->get_logger(), "Error: RL_TYPE %s is not supported, please choose between 'isaacgym' and 'isaaclab'.", rl_type_.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  
  RCLCPP_INFO_STREAM(get_node()->get_logger(), "Set RL_TYPE to " << rl_type_);

  // Determine the specific robot configuration based on the robot type
  is_point_foot_ = (robot_type_.find("PF") != std::string::npos);
  is_wheel_foot_ = (robot_type_.find("WF") != std::string::npos);
  is_sole_foot_  = (robot_type_.find("SF") != std::string::npos);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ControllerBase::on_configure(const rclcpp_lifecycle::State &previous_state) {
  if (!loadRLCfg()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Error in loadRLCfg");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!loadModel()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Error in loadModel");
    return controller_interface::CallbackReturn::ERROR;
  }

  auto &initState = getRobotCfg().initState;
  initJointAngles_.resize(initState.size());
  
  // Initialize joint angles from configuration
  for (size_t i = 0; i < jointNames_.size(); i++) {
    initJointAngles_(i) = initState[jointNames_[i]];
  }

  defaultJointAngles_.resize(jointNames_.size());

  // Subscribe to command velocity topic
  cmdVelSub_ = get_node()->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", 10, 
    std::bind(&ControllerBase::cmdVelCallback, this, std::placeholders::_1));

  RCLCPP_INFO(get_node()->get_logger(), "Controller configured successfully");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ControllerBase::on_activate(const rclcpp_lifecycle::State &previous_state) {
  // Get command interfaces
  joint_position_command_interfaces_.clear();
  joint_velocity_command_interfaces_.clear();
  joint_effort_command_interfaces_.clear();
  
  for (const auto& joint_name : jointNames_) {
    // Find command interfaces by name
    for (auto& interface : command_interfaces_) {
      if (interface.get_name() == joint_name + "/position") {
        joint_position_command_interfaces_.emplace_back(std::ref(interface));
      } else if (interface.get_name() == joint_name + "/velocity") {
        joint_velocity_command_interfaces_.emplace_back(std::ref(interface));
      } else if (interface.get_name() == joint_name + "/effort") {
        joint_effort_command_interfaces_.emplace_back(std::ref(interface));
      }
    }
  }
  
  // Get state interfaces
  joint_position_state_interfaces_.clear();
  joint_velocity_state_interfaces_.clear();
  joint_effort_state_interfaces_.clear();
  imu_state_interfaces_.clear();
  
  for (const auto& joint_name : jointNames_) {
    // Find state interfaces by name
    for (auto& interface : state_interfaces_) {
      if (interface.get_name() == joint_name + "/position") {
        joint_position_state_interfaces_.emplace_back(std::ref(interface));
      } else if (interface.get_name() == joint_name + "/velocity") {
        joint_velocity_state_interfaces_.emplace_back(std::ref(interface));
      } else if (interface.get_name() == joint_name + "/effort") {
        joint_effort_state_interfaces_.emplace_back(std::ref(interface));
      }
    }
  }
  
  // Get IMU state interfaces
  std::vector<std::string> imu_interface_names = {
    "imu_sensor/orientation.x", "imu_sensor/orientation.y", "imu_sensor/orientation.z", "imu_sensor/orientation.w",
    "imu_sensor/angular_velocity.x", "imu_sensor/angular_velocity.y", "imu_sensor/angular_velocity.z",
    "imu_sensor/linear_acceleration.x", "imu_sensor/linear_acceleration.y", "imu_sensor/linear_acceleration.z"
  };
  
  for (const auto& imu_name : imu_interface_names) {
    for (auto& interface : state_interfaces_) {
      if (interface.get_name() == imu_name) {
        imu_state_interfaces_.emplace_back(std::ref(interface));
        break;
      }
    }
  }

  // Initialize default joint angles from current positions
  for (size_t i = 0; i < joint_position_state_interfaces_.size(); i++) {
    auto value_opt = joint_position_state_interfaces_[i].get().get_optional();
    defaultJointAngles_[i] = value_opt.has_value() ? value_opt.value() : 0.0;
  }

  standPercent_ = 0.0;
  loopCount_ = 0;

  RCLCPP_INFO(get_node()->get_logger(), "Controller activated successfully");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ControllerBase::on_deactivate(const rclcpp_lifecycle::State &previous_state) {
  joint_position_command_interfaces_.clear();
  joint_velocity_command_interfaces_.clear();
  joint_effort_command_interfaces_.clear();
  joint_position_state_interfaces_.clear();
  joint_velocity_state_interfaces_.clear();
  joint_effort_state_interfaces_.clear();
  imu_state_interfaces_.clear();
  contact_state_interfaces_.clear();
  
  RCLCPP_INFO(get_node()->get_logger(), "Controller deactivated successfully");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type ControllerBase::update(const rclcpp::Time &time, const rclcpp::Duration &period) {
  // Default implementation - should be overridden by derived classes
  return controller_interface::return_type::OK;
}

} // namespace robot_controller

PLUGINLIB_EXPORT_CLASS(robot_controller::ControllerBase, controller_interface::ControllerInterface)