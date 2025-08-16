// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#ifndef _LIMX_CONTROLLER_BASE_H_
#define _LIMX_CONTROLLER_BASE_H_

#include <rclcpp/rclcpp.hpp>
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include "rr_tron_sim/ContactSensorInterface.h"
#include "rr_tron_sim/HybridJointInterface.h"
#include <std_msgs/msg/float32_multi_array.hpp>
#include <onnxruntime_cxx_api.h>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <lifecycle_msgs/msg/state.hpp>

namespace robot_controller {

// Define scalar and vector types for Eigen
using scalar_t = double;
using vector3_t = Eigen::Matrix<scalar_t, 3, 1>;
using vector_t = Eigen::Matrix<scalar_t, Eigen::Dynamic, 1>;

// Utility class to measure time intervals
class TicToc {
public:
  TicToc() {
    tic();
  }

  void tic() {
    start = std::chrono::system_clock::now();
  }

  double toc() {
    end = std::chrono::system_clock::now();
    std::chrono::duration<double> elapsed_seconds = end - start;
    return elapsed_seconds.count() * 1000;
  }

private:
  std::chrono::time_point<std::chrono::system_clock> start, end;
};

// Structure to hold robot configuration settings
struct RobotCfg {
  // Control configuration settings
  struct ControlCfg {
    float stiffness{0.0};            // Stiffness parameter
    float damping{0.0};              // Damping parameter
    float action_scale_pos{0.0};     // Scaling factor for position action
    float action_scale_vel{0.0};     // Scaling factor for velocity action
    int decimation{0};             // Decimation factor
    float user_torque_limit{0.0};    // User-defined torque limit

    // Print control configuration settings
    void print(rclcpp::Logger logger) {
      RCLCPP_INFO_STREAM(logger, "=======start ObsScales========");
      RCLCPP_INFO_STREAM(logger, "stiffness: " << stiffness);
      RCLCPP_INFO_STREAM(logger, "damping: " << damping);
      RCLCPP_INFO_STREAM(logger, "action_scale_pos: " << action_scale_pos);
      RCLCPP_INFO_STREAM(logger, "action_scale_vel: " << action_scale_vel);
      RCLCPP_INFO_STREAM(logger, "decimation: " << decimation);
      RCLCPP_INFO_STREAM(logger, "=======end ObsScales========\n");
    }
  };

  // Reinforcement learning configuration settings
  struct RlCfg {
    // Observation scaling parameters
    struct ObsScales {
      scalar_t linVel{0.0};            // Linear velocity scaling
      scalar_t angVel{0.0};            // Angular velocity scaling
      scalar_t dofPos{0.0};            // Degree of freedom position scaling
      scalar_t dofVel{0.0};            // Degree of freedom velocity scaling

      // Print observation scaling parameters
      void print(rclcpp::Logger logger) {
        RCLCPP_INFO_STREAM(logger, "=======start ObsScales========");
        RCLCPP_INFO_STREAM(logger, "linVel: " << linVel);
        RCLCPP_INFO_STREAM(logger, "angVel: " << angVel);
        RCLCPP_INFO_STREAM(logger, "dofPos: " << dofPos);
        RCLCPP_INFO_STREAM(logger, "dofVel: " << dofVel);
        RCLCPP_INFO_STREAM(logger, "=======end ObsScales========\n");
      }
    };

    scalar_t clipActions{0.0};       // Action clipping parameter
    scalar_t clipObs{0.0};           // Observation clipping parameter
    ObsScales obsScales;        // Observation scaling settings
  };

  // User command configuration settings
  struct UserCmdCfg {
    double linVel_x{0.0}; 
    double linVel_y{0.0}; 
    double angVel_yaw{0.0}; 

    // Print user command scaling parameters
    void print(rclcpp::Logger logger) {
      RCLCPP_INFO_STREAM(logger, "=======Start User Cmd Scales========");
      RCLCPP_INFO_STREAM(logger, "lin_vel_x: " << linVel_x);
      RCLCPP_INFO_STREAM(logger, "lin_vel_y: " << linVel_y);
      RCLCPP_INFO_STREAM(logger, "ang_vel_yaw: " << angVel_yaw);
      RCLCPP_INFO_STREAM(logger, "=======End User Cmd Scales========\n");
    }
  };

  // gait settings
  struct GaitCfg
  {
    float frequencies;
    float swing_height;
    void print(rclcpp::Logger logger, const char *tag)
    {
      RCLCPP_INFO_STREAM(logger, "=======Start GaitCfg========");
      RCLCPP_INFO_STREAM(logger, "frequencies: " << frequencies);
      RCLCPP_INFO_STREAM(logger, "swing_height: " << swing_height);
      RCLCPP_INFO_STREAM(logger, "=======end GaitCfg========\n");
    }
  };

  RlCfg rlCfg;                   // RL configuration settings
  UserCmdCfg userCmdCfg;         // User command configuration settings
  GaitCfg gaitCfg;
  std::map<std::string, double> initState;  // Initial state settings
  ControlCfg controlCfg;         // Control configuration settings

  // Print robot configuration settings
  void print(rclcpp::Logger logger) {
    rlCfg.obsScales.print(logger);
    controlCfg.print(logger);
    userCmdCfg.print(logger);
    RCLCPP_INFO_STREAM(logger, "clipActions: " << rlCfg.clipActions);
    RCLCPP_INFO_STREAM(logger, "clipObs: " << rlCfg.clipObs);
  }
};

// Base class for controllers
class ControllerBase : public controller_interface::ControllerInterface {
public:
  enum class Mode : uint8_t; // Enumeration for controller modes

  ControllerBase() = default; // Default constructor

  virtual ~ControllerBase() = default; // Virtual destructor

  // Initialize the controller
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

  // Update the controller
  controller_interface::return_type update(const rclcpp::Time &time, const rclcpp::Duration &period) override;

  // Load the model for the controller
  virtual bool loadModel() { return false; }

  // Load RL configuration settings
  virtual bool loadRLCfg() { return false; }

  // Compute encoder for the controller
  virtual void computeEncoder() {}
  
  // Compute actions for the controller
  virtual void computeActions() {}

  // Compute observations for the controller
  virtual void computeObservation() {}

  // Display joint information
  virtual void showJointInfo() {}

  // Handle stand mode
  virtual void handleStandMode() {}

  // Handle walk mode
  virtual void handleWalkMode() {}

protected:
  // Callback function for velocity commands
  virtual void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg){};

  // Get the robot configuration
  virtual RobotCfg &getRobotCfg() { return robotCfg_; }

  scalar_t loopFrequency_; //Control Frequency

  Mode mode_;               // Controller mode
  int64_t loopCount_;       // Loop count
  vector3_t commands_;      // Command vector
  vector3_t scaled_commands_; // Scaled command vector
  RobotCfg robotCfg_{};     // Robot configuration

  std::vector<std::string> jointNames_;          // Joint names
  vector_t measuredRbdState_;                    // Measured RBD state
  // Hardware interface
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> joint_position_command_interfaces_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> joint_velocity_command_interfaces_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>> joint_effort_command_interfaces_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> joint_position_state_interfaces_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> joint_velocity_state_interfaces_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> joint_effort_state_interfaces_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> imu_state_interfaces_;
  std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> contact_state_interfaces_;

  vector_t defaultJointAngles_; // Default joint angles
  vector_t initJointAngles_;    // Initial joint angles in standard standing pose

  scalar_t standPercent_;       // Standing percent
  scalar_t standDuration_;      // Standing duration

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSub_;   // Command velocity subscriber

  std::string robot_type_;      // Type of the robot (e.g., point foot, wheel foot, sole foot)
  std::string rl_type_;      // Type of the rl env (e.g., isaacgym, isaaclab)
  bool is_point_foot_{false};   // Indicates if the robot has a point foot configuration
  bool is_wheel_foot_{false};   // Indicates if the robot has a wheel foot configuration
  bool is_sole_foot_{false};    // Indicates if the robot has a sole foot configuration
};

// Function to compute square of a value
template <typename T>
T square(T a) {
  return a * a;
}

// Function to convert quaternion to ZYX Euler angles
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, 3, 1> quatToZyx(const Eigen::Quaternion<SCALAR_T> &q) {
  Eigen::Matrix<SCALAR_T, 3, 1> zyx;

  SCALAR_T as = std::min(-2. * (q.x() * q.z() - q.w() * q.y()), .99999);
  zyx(0) = std::atan2(2 * (q.x() * q.y() + q.w() * q.z()), square(q.w()) + square(q.x()) - square(q.y()) - square(q.z()));
  zyx(1) = std::asin(as);
  zyx(2) = std::atan2(2 * (q.y() * q.z() + q.w() * q.x()), square(q.w()) - square(q.x()) - square(q.y()) + square(q.z()));
  return zyx;
}

// Function to compute rotation matrix from ZYX Euler angles
template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, 3, 3> getRotationMatrixFromZyxEulerAngles(const Eigen::Matrix<SCALAR_T, 3, 1> &eulerAngles) {
  const SCALAR_T z = eulerAngles(0);
  const SCALAR_T y = eulerAngles(1);
  const SCALAR_T x = eulerAngles(2);

  const SCALAR_T c1 = cos(z);
  const SCALAR_T c2 = cos(y);
  const SCALAR_T c3 = cos(x);
  const SCALAR_T s1 = sin(z);
  const SCALAR_T s2 = sin(y);
  const SCALAR_T s3 = sin(x);

  const SCALAR_T s2s3 = s2 * s3;
  const SCALAR_T s2c3 = s2 * c3;

  // Construct rotation matrix
  Eigen::Matrix<SCALAR_T, 3, 3> rotationMatrix;
  rotationMatrix << c1 * c2,      c1 * s2s3 - s1 * c3,       c1 * s2c3 + s1 * s3,
                    s1 * c2,      s1 * s2s3 + c1 * c3,       s1 * s2c3 - c1 * s3,
                    -s2,          c2 * s3,                   c2 * c3;
  return rotationMatrix;
}
} // namespace

#endif //_LIMX_CONTROLLER_BASE_H_