#pragma once

#include <memory>
#include <vector>
#include <deque>
#include <unordered_map>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/hardware_info.hpp>
// #include <hardware_interface/imu_sensor_interface.h>
// #include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

// #include "hardware_interface/ContactSensorInterface.h"
// #include "hardware_interface/HybridJointInterface.h"
#include "limxsdk/pointfoot_sim.h"

namespace pointfoot_gazebo
{

struct HybridJointData
{
  std::string name;
  double position{};
  double velocity{};
  double effort{};
  double pos_des{};
  double vel_des{};
  double kp{};
  double kd{};
  double ff{};
};

struct ImuData
{
  std::string name;
  double orientation[4]{};
  double orientation_covariance[9]{};
  double angular_velocity[3]{};
  double angular_velocity_covariance[9]{};
  double linear_acceleration[3]{};
  double linear_acceleration_covariance[9]{};
};

class PointFootHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(PointFootHardware);

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &info) override;

  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;

  hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override;

private:
  std::shared_ptr<limxsdk::PointFootSim> pf_;
  size_t motor_number_{0};

  std::vector<HybridJointData> hybrid_joints_;
  std::unordered_map<std::string, std::deque<HybridJointData>> cmd_buffer_;
  std::vector<ImuData> imus_;
  std::unordered_map<std::string, bool> contact_states_;

  double delay_{0.0};
};

} // namespace pointfoot_gazebo
