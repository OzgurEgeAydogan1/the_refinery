// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#include "rr_tron_sim/WheelfootController.h"

#include <angles/angles.h>
#include <pluginlib/class_list_macros.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <numeric>

namespace robot_controller {

controller_interface::CallbackReturn WheelfootController::on_configure(const rclcpp_lifecycle::State &previous_state) {
  auto result = ControllerBase::on_configure(previous_state);
  if (result != controller_interface::CallbackReturn::SUCCESS) {
    return result;
  }
  
  mode_ = Mode::STAND;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn WheelfootController::on_activate(const rclcpp_lifecycle::State &previous_state) {
  auto result = ControllerBase::on_activate(previous_state);
  if (result != controller_interface::CallbackReturn::SUCCESS) {
    return result;
  }

  for (size_t i = 0; i < joint_position_state_interfaces_.size(); i++) {
    auto pos_opt = joint_position_state_interfaces_[i].get().get_optional();
    double pos_val = pos_opt.has_value() ? pos_opt.value() : 0.0;
    RCLCPP_INFO_STREAM(get_node()->get_logger(), "starting joint position: " << pos_val);
    defaultJointAngles_[i] = pos_val;
  }

  standPercent_ += 1 / (standDuration_ * loopFrequency_);
  loopCount_ = 0;
  mode_ = Mode::STAND;
  
  return controller_interface::CallbackReturn::SUCCESS;
}

// Update function called periodically
controller_interface::return_type WheelfootController::update(const rclcpp::Time &time, const rclcpp::Duration &period) {
  switch (mode_) {
    case Mode::STAND:
    initJointAngles_(1, 0) = -0.9;
    initJointAngles_(5, 0) = 0.9;
      handleStandMode();
      break;
    case Mode::WALK:
    initJointAngles_(1, 0) = -0.0;
    initJointAngles_(5, 0) = 0.0;
      handleWalkMode();
      break;
  }

  loopCount_++;
  return controller_interface::return_type::OK;
}

// Handle walking mode
void WheelfootController::handleWalkMode() {
  TicToc dida;
  // Compute observation & actions
  if (robotCfg_.controlCfg.decimation == 0) {
    RCLCPP_ERROR(get_node()->get_logger(), "Error robotCfg_.controlCfg.decimation");
    return;
  }
  if (loopCount_ % robotCfg_.controlCfg.decimation == 0) {
    computeObservation();
    computeEncoder();
    computeActions();

    // Limit action range
    scalar_t actionMin = -robotCfg_.rlCfg.clipActions;
    scalar_t actionMax = robotCfg_.rlCfg.clipActions;
    std::transform(actions_.begin(), actions_.end(), actions_.begin(),
                   [actionMin, actionMax](scalar_t x) { return std::max(actionMin, std::min(actionMax, x)); });
  }

  // Set action
  vector_t jointPos(joint_position_state_interfaces_.size()), jointVel(joint_velocity_state_interfaces_.size());
  for (size_t i = 0; i < joint_position_state_interfaces_.size(); i++) {
    auto pos_opt = joint_position_state_interfaces_[i].get().get_optional();
    auto vel_opt = joint_velocity_state_interfaces_[i].get().get_optional();
    jointPos(i) = pos_opt.has_value() ? pos_opt.value() : 0.0;
    jointVel(i) = vel_opt.has_value() ? vel_opt.value() : 0.0;
  }
  int wheel_L_idx = rl_type_ == "isaacgym" ? 3 : 6, wheel_R_idx = 7;
  // in wheel mode, wheel joint actions differ from others
  for (size_t i = 0; i < joint_position_command_interfaces_.size(); i++) {
    if (i != wheel_L_idx && i != wheel_R_idx) { // not wheel
      scalar_t actionMin =
          jointPos(i) - initJointAngles_(i, 0) +
          (robotCfg_.controlCfg.damping * jointVel(i) - robotCfg_.controlCfg.user_torque_limit) / robotCfg_.controlCfg.stiffness;
      scalar_t actionMax =
          jointPos(i) - initJointAngles_(i, 0) +
          (robotCfg_.controlCfg.damping * jointVel(i) + robotCfg_.controlCfg.user_torque_limit) / robotCfg_.controlCfg.stiffness;
      actions_[i] = std::max(actionMin / robotCfg_.controlCfg.action_scale_pos,
                            std::min(actionMax / robotCfg_.controlCfg.action_scale_pos, (scalar_t)actions_[i]));
      scalar_t pos_des = actions_[i] * robotCfg_.controlCfg.action_scale_pos + initJointAngles_(i, 0);
      joint_position_command_interfaces_[i].get().set_value(pos_des);
      lastActions_(i, 0) = actions_[i];
    } else {
      scalar_t actionMin = (jointVel(i) - wheelJointTorqueLimit_ / wheelJointDamping_);
      scalar_t actionMax = (jointVel(i) + wheelJointTorqueLimit_ / wheelJointDamping_);
      lastActions_(i, 0) = actions_[i];
      actions_[i] = std::max(actionMin / wheelJointDamping_,
                    std::min(actionMax / wheelJointDamping_, (scalar_t) actions_[i]));
      scalar_t velocity_des = actions_[i] * wheelJointDamping_;
      joint_velocity_command_interfaces_[i].get().set_value(velocity_des);
    }
  }
}

// Handle standing mode
void WheelfootController::handleStandMode() {
  int wheel_L_idx = rl_type_ == "isaacgym" ? 3 : 6, wheel_R_idx = 7;
  if (standPercent_ < 1) {
    for (int j = 0; j < joint_position_command_interfaces_.size(); j++) {
      if (j != wheel_L_idx && j != wheel_R_idx) { // not wheel
        scalar_t pos_des = defaultJointAngles_[j] * (1 - standPercent_) + initJointAngles_[j] * standPercent_;
        joint_position_command_interfaces_[j].get().set_value(pos_des);
      }
      else {
        joint_velocity_command_interfaces_[j].get().set_value(0.0);
      }
    }
    standPercent_ += 3 / (standDuration_ * loopFrequency_);
  } else {
    mode_ = Mode::WALK;
  }
}

bool WheelfootController::loadModel() {
  // Load ONNX models for policy, encoder, and gait generator.

  std::string policyModelPath;
  if (!get_node()->get_parameter("/policyFile", policyModelPath)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to retrieve policy path from the parameter server!");
    return false;
  }

  std::string encoderModelPath;
  if (!get_node()->get_parameter("/encoderFile", encoderModelPath)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to retrieve encoder path from the parameter server!");
    return false;
  }

  // Create ONNX environment
  onnxEnvPrt_.reset(new Ort::Env(ORT_LOGGING_LEVEL_WARNING, "PointFootOnnxController"));

  // Create session options
  Ort::SessionOptions sessionOptions;
  sessionOptions.SetIntraOpNumThreads(1);
  sessionOptions.SetInterOpNumThreads(1);

  Ort::AllocatorWithDefaultOptions allocator;

  // Policy session
  RCLCPP_INFO(get_node()->get_logger(), "Loading policy from: %s", policyModelPath.c_str());
  policySessionPtr_ = std::make_unique<Ort::Session>(*onnxEnvPrt_, policyModelPath.c_str(), sessionOptions);
  policyInputNames_.clear();
  policyOutputNames_.clear();
  policyInputShapes_.clear();
  policyOutputShapes_.clear();
  for (size_t i = 0; i < policySessionPtr_->GetInputCount(); i++) {
    auto input_name = policySessionPtr_->GetInputNameAllocated(i, allocator);
    policyInputNames_.push_back(input_name.get());
    policyInputShapes_.push_back(policySessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
    RCLCPP_INFO(get_node()->get_logger(), "GetInputName: %s", input_name.get());
    std::vector<int64_t> shape = policySessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
    std::string shapeString;
    for (size_t j = 0; j < shape.size(); ++j) {
      shapeString += std::to_string(shape[j]);
      if (j != shape.size() - 1) {
        shapeString += ", ";
      }
    }
    RCLCPP_INFO(get_node()->get_logger(), "Shape: [%s]", shapeString.c_str());
  }
  for (size_t i = 0; i < policySessionPtr_->GetOutputCount(); i++) {
    auto output_name = policySessionPtr_->GetOutputNameAllocated(i, allocator);
    policyOutputNames_.push_back(output_name.get());
    RCLCPP_INFO(get_node()->get_logger(), "GetOutputName: %s", output_name.get());
    policyOutputShapes_.push_back(policySessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
    std::vector<int64_t> shape = policySessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
    std::string shapeString;
    for (size_t j = 0; j < shape.size(); ++j) {
      shapeString += std::to_string(shape[j]);
      if (j != shape.size() - 1) {
        shapeString += ", ";
      }
    }
    RCLCPP_INFO(get_node()->get_logger(), "Shape: [%s]", shapeString.c_str());
  }

  // Encoder session
  RCLCPP_INFO(get_node()->get_logger(), "Loading encoder from: %s", encoderModelPath.c_str());
  encoderSessionPtr_ = std::make_unique<Ort::Session>(*onnxEnvPrt_, encoderModelPath.c_str(), sessionOptions);
  encoderInputNames_.clear();
  encoderOutputNames_.clear();
  encoderInputShapes_.clear();
  encoderOutputShapes_.clear();
  for (size_t i = 0; i < encoderSessionPtr_->GetInputCount(); i++) {
    auto input_name = encoderSessionPtr_->GetInputNameAllocated(i, allocator);
    encoderInputNames_.push_back(input_name.get());
    encoderInputShapes_.push_back(encoderSessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
    RCLCPP_INFO(get_node()->get_logger(), "GetInputName: %s", input_name.get());
    std::vector<int64_t> shape = encoderSessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
    std::string shapeString;
    for (size_t j = 0; j < shape.size(); ++j) {
      shapeString += std::to_string(shape[j]);
      if (j != shape.size() - 1) {
        shapeString += ", ";
      }
    }
    RCLCPP_INFO(get_node()->get_logger(), "Shape: [%s]", shapeString.c_str());
  }
  for (size_t i = 0; i < encoderSessionPtr_->GetOutputCount(); i++) {
    auto output_name = encoderSessionPtr_->GetOutputNameAllocated(i, allocator);
    encoderOutputNames_.push_back(output_name.get());
    RCLCPP_INFO(get_node()->get_logger(), "GetOutputName: %s", output_name.get());
    encoderOutputShapes_.push_back(encoderSessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
    std::vector<int64_t> shape = encoderSessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
    std::string shapeString;
    for (size_t j = 0; j < shape.size(); ++j) {
      shapeString += std::to_string(shape[j]);
      if (j != shape.size() - 1) {
        shapeString += ", ";
      }
    }
    RCLCPP_INFO(get_node()->get_logger(), "Shape: [%s]", shapeString.c_str());
  }

  RCLCPP_INFO(get_node()->get_logger(), "Successfully loaded ONNX models!");
  return true;
}

// Loads the reinforcement learning configuration.
bool WheelfootController::loadRLCfg() {
  auto &initState = robotCfg_.initState;
  WheelBipedRobotCfg::ControlCfg &controlCfg = robotCfg_.controlCfg;
  WheelBipedRobotCfg::RlCfg::ObsScales &obsScales = robotCfg_.rlCfg.obsScales;

  try {
    // Load parameters from ROS parameter server.
    int error = 0;
    if (rl_type_ == "isaacgym") {
      error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/joint_names_gym", jointNames_));
    }
    else {
      error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/joint_names_lab", jointNames_));
    }
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/abad_L_Joint", initState["abad_L_Joint"]));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/hip_L_Joint", initState["hip_L_Joint"]));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/knee_L_Joint", initState["knee_L_Joint"]));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/abad_R_Joint", initState["abad_R_Joint"]));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/hip_R_Joint", initState["hip_R_Joint"]));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/knee_R_Joint", initState["knee_R_Joint"]));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/stand_mode/stand_duration", standDuration_));
    error += static_cast<int>(!get_node()->get_parameter("/robot_hw/loop_frequency", loopFrequency_));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/control/stiffness", controlCfg.stiffness));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/control/damping", controlCfg.damping));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/control/action_scale_pos", controlCfg.action_scale_pos));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/control/decimation", controlCfg.decimation));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/control/user_torque_limit", controlCfg.user_torque_limit));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/normalization/clip_scales/clip_observations", robotCfg_.rlCfg.clipObs));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/normalization/clip_scales/clip_actions", robotCfg_.rlCfg.clipActions));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/normalization/obs_scales/lin_vel", obsScales.linVel));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/normalization/obs_scales/ang_vel", obsScales.angVel));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/normalization/obs_scales/dof_pos", obsScales.dofPos));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/normalization/obs_scales/dof_vel", obsScales.dofVel));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/size/actions_size", actionsSize_));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/size/observations_size", observationSize_));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/size/obs_history_length", obsHistoryLength_));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/size/encoder_output_size", encoderOutputSize_));

    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/imu_orientation_offset/yaw", imu_orientation_offset[0]));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/imu_orientation_offset/pitch", imu_orientation_offset[1]));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/imu_orientation_offset/roll", imu_orientation_offset[2]));

    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/user_cmd_scales/lin_vel_x", robotCfg_.userCmdCfg.linVel_x));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/user_cmd_scales/lin_vel_y", robotCfg_.userCmdCfg.linVel_y));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/user_cmd_scales/ang_vel_yaw", robotCfg_.userCmdCfg.angVel_yaw));

    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/wheel_R_Joint", initState["wheel_R_Joint"]));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/wheel_L_Joint", initState["wheel_L_Joint"]));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/control/wheel_joint_damping", wheelJointDamping_));
    error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/control/wheel_joint_torque_limit", wheelJointTorqueLimit_));
    std::vector<long> jointPosIdxs_long;
    if (rl_type_ == "isaacgym") {
      error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/size/jointpos_idxs_gym", jointPosIdxs_long));
    }
    else {
      error += static_cast<int>(!get_node()->get_parameter("/PointfootCfg/size/jointpos_idxs_lab", jointPosIdxs_long));
    }
    // Convert long vector to int vector
    jointPosIdxs_.clear();
    for (const auto& idx : jointPosIdxs_long) {
      jointPosIdxs_.push_back(static_cast<int>(idx));
    }
    
    if (error) {
      RCLCPP_ERROR(get_node()->get_logger(), "Load parameters from ROS parameter server error!!!");
    }
    if (standDuration_ <= 0.5) {
      RCLCPP_ERROR(get_node()->get_logger(), "standDuration_ must be larger than 0.5!!!");
    }

    encoderInputSize_ = obsHistoryLength_ * observationSize_;
    robotCfg_.print(get_node()->get_logger());

    // Resize vectors.
    actions_.resize(actionsSize_);
    observations_.resize(observationSize_);
    proprioHistoryVector_.resize(observationSize_ * obsHistoryLength_);
    encoderOut_.resize(encoderOutputSize_);
    lastActions_.resize(actionsSize_);

    // Initialize vectors.
    lastActions_.setZero();
    commands_.setZero();
    scaled_commands_.setZero();
    baseLinVel_.setZero();
    basePosition_.setZero();
  } catch (const std::exception &e) {
    // Error handling.
    RCLCPP_ERROR(get_node()->get_logger(), "Error in the PointfootCfg: %s", e.what());
    return false;
  }

  return true;
}

void WheelfootController::computeObservation() {
  // Get IMU orientation
  Eigen::Quaterniond q_wi;
  auto qx_opt = imu_state_interfaces_[0].get().get_optional();
  auto qy_opt = imu_state_interfaces_[1].get().get_optional();
  auto qz_opt = imu_state_interfaces_[2].get().get_optional();
  auto qw_opt = imu_state_interfaces_[3].get().get_optional();
  q_wi.coeffs()(0) = qx_opt.has_value() ? qx_opt.value() : 0.0; // x
  q_wi.coeffs()(1) = qy_opt.has_value() ? qy_opt.value() : 0.0; // y
  q_wi.coeffs()(2) = qz_opt.has_value() ? qz_opt.value() : 0.0; // z
  q_wi.coeffs()(3) = qw_opt.has_value() ? qw_opt.value() : 1.0; // w
  // Convert quaternion to ZYX Euler angles and calculate inverse rotation matrix
  vector3_t zyx = quatToZyx(q_wi);
  matrix_t inverseRot = getRotationMatrixFromZyxEulerAngles(zyx).inverse();

  // Define gravity vector and project it to the body frame
  vector3_t gravityVector(0, 0, -1);
  vector3_t projectedGravity(inverseRot * gravityVector);

  // Get base angular velocity and apply orientation offset
  auto wx_opt = imu_state_interfaces_[4].get().get_optional();
  auto wy_opt = imu_state_interfaces_[5].get().get_optional();
  auto wz_opt = imu_state_interfaces_[6].get().get_optional();
  vector3_t baseAngVel(wx_opt.has_value() ? wx_opt.value() : 0.0,
                       wy_opt.has_value() ? wy_opt.value() : 0.0,
                       wz_opt.has_value() ? wz_opt.value() : 0.0);
  vector3_t _zyx(imu_orientation_offset[0], imu_orientation_offset[1], imu_orientation_offset[2]);
  matrix_t rot = getRotationMatrixFromZyxEulerAngles(_zyx);
  baseAngVel = rot * baseAngVel;
  projectedGravity = rot * projectedGravity;

  // Get initial state of joints
  auto &initState = robotCfg_.initState;
  vector_t jointPos(initState.size());
  vector_t jointVel(initState.size());
  for (size_t i = 0; i < joint_position_state_interfaces_.size(); ++i) {
    auto pos_opt = joint_position_state_interfaces_[i].get().get_optional();
    auto vel_opt = joint_velocity_state_interfaces_[i].get().get_optional();
    jointPos(i) = pos_opt.has_value() ? pos_opt.value() : 0.0;
    jointVel(i) = vel_opt.has_value() ? vel_opt.value() : 0.0;
  }

  vector_t actions(lastActions_);

  // Define command scaler and observation vector
  matrix_t commandScaler = Eigen::DiagonalMatrix<scalar_t, 3>(robotCfg_.userCmdCfg.linVel_x,
                                                              robotCfg_.userCmdCfg.linVel_y,
                                                              robotCfg_.userCmdCfg.angVel_yaw);

  vector_t obs(observationSize_);
  vector3_t scaled_commands = commandScaler * commands_;
  // Populate observation vector
  vector_t jointPos_value = (jointPos - initJointAngles_) * robotCfg_.rlCfg.obsScales.dofPos;
  vector_t jointPos_input;
  jointPos_input.resize(jointPosIdxs_.size());
  for (int i = 0; i < jointPosIdxs_.size(); i++){
    jointPos_input(i) = jointPos_value(jointPosIdxs_[i]);
  }
  
  obs << baseAngVel * robotCfg_.rlCfg.obsScales.angVel,
      projectedGravity,
      jointPos_input,
      jointVel * robotCfg_.rlCfg.obsScales.dofVel,
      actions;
      // remove scaled_commands;

  if (isfirstRecObs_)
  {
    int64_t inputSize = std::accumulate(encoderInputShapes_[0].begin(), encoderInputShapes_[0].end(),
                                        static_cast<int64_t>(1), std::multiplies<int64_t>());
    proprioHistoryBuffer_.resize(inputSize);
    for (size_t i = 0; i < obsHistoryLength_; i++)
    {
        proprioHistoryBuffer_.segment(i * observationSize_,
                                        observationSize_) = obs.cast<tensor_element_t>();
    }
    isfirstRecObs_ = false;
  }
  proprioHistoryBuffer_.head(proprioHistoryBuffer_.size() - observationSize_) = proprioHistoryBuffer_.tail(
      proprioHistoryBuffer_.size() - observationSize_);
  proprioHistoryBuffer_.tail(observationSize_) = obs.cast<tensor_element_t>();

  // Update observation, scaled commands, and proprioceptive history vector
  for (size_t i = 0; i < obs.size(); i++) {
    observations_[i] = static_cast<tensor_element_t>(obs(i));
  }
  for (size_t i = 0; i < scaled_commands_.size(); i++) {
    scaled_commands_[i] = static_cast<tensor_element_t>(scaled_commands(i));
  }
  for (size_t i = 0; i < proprioHistoryBuffer_.size(); i++)
  {
      proprioHistoryVector_[i] = static_cast<tensor_element_t>(proprioHistoryBuffer_(i));
  }

  // Limit observation range
  scalar_t obsMin = -robotCfg_.rlCfg.clipObs;
  scalar_t obsMax = robotCfg_.rlCfg.clipObs;
  std::transform(observations_.begin(), observations_.end(), observations_.begin(),
                 [obsMin, obsMax](scalar_t x)
                 { return std::max(obsMin, std::min(obsMax, x)); });
}

void WheelfootController::computeEncoder() {
  Ort::MemoryInfo memoryInfo = Ort::MemoryInfo::CreateCpu(OrtAllocatorType::OrtArenaAllocator,
                                                          OrtMemType::OrtMemTypeDefault);
  std::vector<Ort::Value> inputValues;
  inputValues.push_back(Ort::Value::CreateTensor<tensor_element_t>(memoryInfo, proprioHistoryBuffer_.data(),
                                                                    proprioHistoryBuffer_.size(),
                                                                    encoderInputShapes_[0].data(),
                                                                    encoderInputShapes_[0].size()));

  Ort::RunOptions runOptions;
  std::vector<Ort::Value> outputValues =
      encoderSessionPtr_->Run(runOptions, encoderInputNames_.data(), inputValues.data(), 1,
                              encoderOutputNames_.data(), 1);
  for (int i = 0; i < encoderOutputSize_; i++)
  {
      encoderOut_[i] = *(outputValues[0].GetTensorMutableData<tensor_element_t>() + i);
  }

}

// Computes actions using the policy model.
void WheelfootController::computeActions() {
  // Create input tensor object
  Ort::MemoryInfo memoryInfo = Ort::MemoryInfo::CreateCpu(OrtAllocatorType::OrtArenaAllocator,
                                                          OrtMemType::OrtMemTypeDefault);
  std::vector<Ort::Value> inputValues;
  std::vector<tensor_element_t> combined_obs;
  for (const auto &item : encoderOut_)
  {
    combined_obs.push_back(item);
  }
  for (const auto &item : observations_) {
    combined_obs.push_back(item);
  }
  for (int i = 0; i < scaled_commands_.size(); i++)
  {
    combined_obs.push_back(scaled_commands_[i]);
  }

  inputValues.push_back(
      Ort::Value::CreateTensor<tensor_element_t>(memoryInfo, combined_obs.data(), combined_obs.size(),
                                                  policyInputShapes_[0].data(), policyInputShapes_[0].size()));
  // Run inference
  Ort::RunOptions runOptions;
  std::vector<Ort::Value> outputValues = policySessionPtr_->Run(runOptions, policyInputNames_.data(),
                                                                inputValues.data(), 1, policyOutputNames_.data(),
                                                                1);

  for (size_t i = 0; i < actionsSize_; i++) {
    actions_[i] = *(outputValues[0].GetTensorMutableData<tensor_element_t>() + i);
  }
}

void WheelfootController::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
  // Update the commands with the linear and angular velocities from the Twist message.

  // Set linear x velocity.
  commands_(0) = (msg->linear.x > 1.0 ? 1.0 : (msg->linear.x < -1.0 ? -1.0 : msg->linear.x));

  // Set linear y velocity.
  commands_(1) = (msg->linear.y > 1.0 ? 1.0 : (msg->linear.y < -1.0 ? -1.0 : msg->linear.y));

  // Set angular z velocity.
  commands_(2) = (msg->angular.z > 1.0 ? 1.0 : (msg->angular.z < -1.0 ? -1.0 : msg->angular.z));
}

} // namespace

// Export the class as a plugin.
PLUGINLIB_EXPORT_CLASS(robot_controller::WheelfootController, controller_interface::ControllerInterface)