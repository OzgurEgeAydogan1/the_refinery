// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#ifndef _LIMX_CONTROLLER_BASE_HPP_
#define _LIMX_CONTROLLER_BASE_HPP_

#include <onnxruntime_cxx_api.h>
#include <Eigen/Geometry>
#include <memory>
#include <vector>
#include <map>
#include <string>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_interface.hpp"

namespace tron_rl_controller {

// Define scalar and vector types for Eigen
using scalar_t = double;
using vector3_t = Eigen::Matrix<scalar_t, 3, 1>;
using vector_t = Eigen::Matrix<scalar_t, Eigen::Dynamic, 1>;

// Utility class to measure time intervals
class TicToc {
public:
  TicToc() { tic(); }

  void tic() { start_ = std::chrono::system_clock::now(); }

  double toc() {
    end_ = std::chrono::system_clock::now();
    std::chrono::duration<double> elapsed_seconds = end_ - start_;
    return elapsed_seconds.count() * 1000.0;
  }

private:
  std::chrono::time_point<std::chrono::system_clock> start_, end_;
};

// Robot configuration
struct RobotCfg {
  struct ControlCfg {
    float stiffness{0.0};
    float damping{0.0};
    float action_scale_pos{0.0};
    float action_scale_vel{0.0};
    int decimation{0};
    float user_torque_limit{0.0};

    void print(rclcpp::Logger logger) const {
      RCLCPP_INFO(logger, "=======start ControlCfg========");
      RCLCPP_INFO(logger, "stiffness: %f", stiffness);
      RCLCPP_INFO(logger, "damping: %f", damping);
      RCLCPP_INFO(logger, "action_scale_pos: %f", action_scale_pos);
      RCLCPP_INFO(logger, "action_scale_vel: %f", action_scale_vel);
      RCLCPP_INFO(logger, "decimation: %d", decimation);
      RCLCPP_INFO(logger, "user_torque_limit: %f", user_torque_limit);
      RCLCPP_INFO(logger, "=======end ControlCfg========\n");
    }
  };

  struct RlCfg {
    struct ObsScales {
      scalar_t linVel{0.0};
      scalar_t angVel{0.0};
      scalar_t dofPos{0.0};
      scalar_t dofVel{0.0};

      void print(rclcpp::Logger logger) const {
        RCLCPP_INFO(logger, "=======start ObsScales========");
        RCLCPP_INFO(logger, "linVel: %f", linVel);
        RCLCPP_INFO(logger, "angVel: %f", angVel);
        RCLCPP_INFO(logger, "dofPos: %f", dofPos);
        RCLCPP_INFO(logger, "dofVel: %f", dofVel);
        RCLCPP_INFO(logger, "=======end ObsScales========\n");
      }
    };

    scalar_t clipActions{0.0};
    scalar_t clipObs{0.0};
    ObsScales obsScales;
  };

  struct UserCmdCfg {
    double linVel_x{0.0};
    double linVel_y{0.0};
    double angVel_yaw{0.0};

    void print(rclcpp::Logger logger) const {
      RCLCPP_INFO(logger, "=======Start User Cmd Scales========");
      RCLCPP_INFO(logger, "lin_vel_x: %f", linVel_x);
      RCLCPP_INFO(logger, "lin_vel_y: %f", linVel_y);
      RCLCPP_INFO(logger, "ang_vel_yaw: %f", angVel_yaw);
      RCLCPP_INFO(logger, "=======End User Cmd Scales========\n");
    }
  };

  struct GaitCfg {
    float frequencies{0.0};
    float swing_height{0.0};
    void print(rclcpp::Logger logger) const {
      RCLCPP_INFO(logger, "=======Start GaitCfg========");
      RCLCPP_INFO(logger, "frequencies: %f", frequencies);
      RCLCPP_INFO(logger, "swing_height: %f", swing_height);
      RCLCPP_INFO(logger, "=======end GaitCfg========\n");
    }
  };

  RlCfg rlCfg;
  UserCmdCfg userCmdCfg;
  GaitCfg gaitCfg;
  std::map<std::string, double> initState;
  ControlCfg controlCfg;

  void print(rclcpp::Logger logger) const {
    rlCfg.obsScales.print(logger);
    controlCfg.print(logger);
    userCmdCfg.print(logger);
    RCLCPP_INFO(logger, "clipActions: %f", rlCfg.clipActions);
    RCLCPP_INFO(logger, "clipObs: %f", rlCfg.clipObs);
  }
};

// TronRLController inherits ROS2 controller_interface
class TronRLController : public controller_interface::ControllerInterface {
public:
  using tensor_element_t = float;
  using matrix_t = Eigen::Matrix<scalar_t, Eigen::Dynamic, Eigen::Dynamic>;

  enum class Mode : uint8_t { STAND, WALK };

  TronRLController() = default;
  virtual ~TronRLController() = default;

  // ROS2 controller lifecycle methods
  controller_interface::return_type init(const std::string &controller_name) override;
  controller_interface::return_type update(const rclcpp::Time &time,
                                           const rclcpp::Duration &period) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

protected:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

  RobotCfg &getRobotCfg() { return robotCfg_; }

  scalar_t loopFrequency_;
  Mode mode_{Mode::STAND};
  int64_t loopCount_{0};
  vector3_t commands_;
  vector3_t scaled_commands_;
  RobotCfg robotCfg_;

  std::vector<std::string> jointNames_;
  vector_t measuredRbdState_;

  std::vector<size_t> joint_pos_state_idx_;
  std::vector<size_t> joint_vel_state_idx_;
  std::vector<size_t> joint_pos_cmd_idx_;

  vector3_t baseLinVel_;
  vector3_t basePosition_;
  vector_t lastActions_;

  int actionsSize_;
  int observationSize_;
  int obsHistoryLength_;

  // ONNX members
  std::string policyFilePath_;
  std::shared_ptr<Ort::Env> onnxEnvPtr_;
  std::unique_ptr<Ort::Session> policySessionPtr_;
  std::unique_ptr<Ort::Session> encoderSessionPtr_;
  std::vector<std::vector<int64_t>> policyInputShapes_;
  std::vector<std::vector<int64_t>> policyOutputShapes_;
  std::vector<const char *> policyInputNames_;
  std::vector<const char *> policyOutputNames_;
  std::vector<std::vector<int64_t>> encoderInputShapes_;
  std::vector<std::vector<int64_t>> encoderOutputShapes_;
  std::vector<const char *> encoderInputNames_;
  std::vector<const char *> encoderOutputNames_;
  std::vector<tensor_element_t> proprioHistoryVector_;
  Eigen::Matrix<tensor_element_t, Eigen::Dynamic, 1> proprioHistoryBuffer_;
  std::vector<tensor_element_t> actions_;
  std::vector<tensor_element_t> observations_;
  std::vector<tensor_element_t> encoderOut_;

private:
  double gait_index_{0.0};
  bool isfirstRecObs_{true};

  // ROS2 subscription
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
};

// Utility functions
template <typename T>
T square(T a) { return a * a; }

template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, 3, 1> quatToZyx(const Eigen::Quaternion<SCALAR_T> &q) {
  Eigen::Matrix<SCALAR_T, 3, 1> zyx;
  SCALAR_T as = std::min(-2. * (q.x() * q.z() - q.w() * q.y()), .99999);
  zyx(0) = std::atan2(2 * (q.x() * q.y() + q.w() * q.z()),
                      square(q.w()) + square(q.x()) - square(q.y()) - square(q.z()));
  zyx(1) = std::asin(as);
  zyx(2) = std::atan2(2 * (q.y() * q.z() + q.w() * q.x()),
                      square(q.w()) - square(q.x()) - square(q.y()) + square(q.z()));
  return zyx;
}

template <typename SCALAR_T>
Eigen::Matrix<SCALAR_T, 3, 3> getRotationMatrixFromZyxEulerAngles(const Eigen::Matrix<SCALAR_T, 3, 1> &eulerAngles) {
  const SCALAR_T z = eulerAngles(0), y = eulerAngles(1), x = eulerAngles(2);
  const SCALAR_T c1 = cos(z), c2 = cos(y), c3 = cos(x);
  const SCALAR_T s1 = sin(z), s2 = sin(y), s3 = sin(x);
  Eigen::Matrix<SCALAR_T, 3, 3> rotationMatrix;
  rotationMatrix << c1 * c2, c1 * s2 * s3 - s1 * c3, c1 * s2 * c3 + s1 * s3,
                    s1 * c2, s1 * s2 * s3 + c1 * c3, s1 * s2 * c3 - c1 * s3,
                    -s2,     c2 * s3,               c2 * c3;
  return rotationMatrix;
}

}  // namespace tron_rl_controller

#endif  //_LIMX_CONTROLLER_BASE_HPP_
