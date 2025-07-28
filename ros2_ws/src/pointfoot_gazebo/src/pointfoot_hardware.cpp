#include "pointfoot_gazebo/pointfoot_hardware.hpp"
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace pointfoot_gazebo
{

hardware_interface::CallbackReturn PointFootHardware::on_init(const hardware_interface::HardwareInfo &info)
{
    if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    pf_sim_ = limxsdk::PointFootSim::getInstance();
    if (!pf_sim_)
    {
        RCLCPP_ERROR(rclcpp::get_logger("PointFootHardware"), "Failed to get PointFootSim instance");
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (!pf_sim_->init("127.0.0.1"))
    {
        RCLCPP_ERROR(rclcpp::get_logger("PointFootHardware"), "Failed to initialize PointFootSim");
        return hardware_interface::CallbackReturn::ERROR;
    }

    motor_number_ = pf_sim_->getMotorNumber();
    joint_positions_.assign(motor_number_, 0.0);
    joint_velocities_.assign(motor_number_, 0.0);
    joint_efforts_.assign(motor_number_, 0.0);
    joint_position_commands_.assign(motor_number_, 0.0);
    joint_velocity_commands_.assign(motor_number_, 0.0);
    joint_effort_commands_.assign(motor_number_, 0.0);
    joint_kp_commands_.assign(motor_number_, 0.0);
    joint_kd_commands_.assign(motor_number_, 0.0);

    contact_states_.clear();
    imu_data_.clear();

    RCLCPP_INFO(rclcpp::get_logger("PointFootHardware"), "PointFootHardware initialized with %d motors", motor_number_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PointFootHardware::on_configure(const rclcpp_lifecycle::State &)
{
    return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> PointFootHardware::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for (size_t i = 0; i < motor_number_; ++i)
    {
        state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joint_positions_[i]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &joint_velocities_[i]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &joint_efforts_[i]));
    }
    return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> PointFootHardware::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    for (size_t i = 0; i < motor_number_; ++i)
    {
        command_interfaces.emplace_back(hardware_interface::CommandInterface(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joint_position_commands_[i]));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &joint_velocity_commands_[i]));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &joint_effort_commands_[i]));
    }
    return command_interfaces;
}

hardware_interface::return_type PointFootHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
    limxsdk::RobotState state;
    if (pf_sim_->getRobotState(state))
    {
        for (size_t i = 0; i < motor_number_ && i < state.q.size(); ++i)
        {
            joint_positions_[i] = state.q[i];
            joint_velocities_[i] = state.dq[i];
            joint_efforts_[i] = state.tau[i];
        }
    }

    // Contact sensor update
    for (auto &contact : contact_states_)
    {
        contact.second = pf_sim_->getContactState(contact.first);
    }

    // IMU data update
    for (auto &imu : imu_data_)
    {
        pf_sim_->getImuData(imu.first, imu.second);
    }

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type PointFootHardware::write(const rclcpp::Time &, const rclcpp::Duration &)
{
    limxsdk::RobotCmd cmd(motor_number_);
    cmd.q = joint_position_commands_;
    cmd.dq = joint_velocity_commands_;
    cmd.tau = joint_effort_commands_;
    cmd.Kp = joint_kp_commands_;
    cmd.Kd = joint_kd_commands_;

    pf_sim_->sendRobotCmd(cmd);
    return hardware_interface::return_type::OK;
}

} // namespace pointfoot_gazebo

PLUGINLIB_EXPORT_CLASS(pointfoot_gazebo::PointFootHardware, hardware_interface::SystemInterface)
