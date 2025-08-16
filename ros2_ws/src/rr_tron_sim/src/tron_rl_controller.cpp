// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#include "robot_controllers/tron_rl_controller.hpp"
#include <onnxruntime_cxx_api.h>
#include <algorithm>
#include <numeric>

namespace tron_rl_controller {

// ROS2 controller init
controller_interface::return_type TronRLController::init(
    std::shared_ptr<hardware_interface::RobotHardware> robot_hw,
    const std::string &controller_name
) {
    const char* rl_value = std::getenv("RL_TYPE");
    if (rl_value && strlen(rl_value) > 0) {
        rl_type_ = std::string(rl_value);
    } else {
        RCLCPP_ERROR(rclcpp::get_logger("tron_rl_controller"), 
                     "Error: Please set RL_TYPE using 'export RL_TYPE=<isaacgym/isaaclab>'");
        abort();
    }

    if (rl_type_ != "isaacgym" && rl_type_ != "isaaclab") {
        RCLCPP_ERROR(rclcpp::get_logger("tron_rl_controller"), 
                     "Error: RL_TYPE %s not supported. Use 'isaacgym' or 'isaaclab'", rl_type_.c_str());
        abort();
    }

    RCLCPP_INFO(rclcpp::get_logger("tron_rl_controller"), "Set RL_TYPE to %s", rl_type_.c_str());

    if (!loadRLCfg()) {
        RCLCPP_ERROR(rclcpp::get_logger("tron_rl_controller"), "Error in loadRLCfg");
    }
    if (!loadModel()) {
        RCLCPP_ERROR(rclcpp::get_logger("tron_rl_controller"), "Error in loadModel");
    }

    auto &initState = getRobotCfg().initState;

    // Hardware interface
    auto hybridJointInterface = robot_hw->get<robot_common::HybridJointInterface>();

    initJointAngles_.resize(initState.size());
    std::string jointNamesStr;
    for (size_t i = 0; i < jointNames_.size(); i++) {
        hybridJointHandles_.push_back(hybridJointInterface->getHandle(jointNames_[i]));
        initJointAngles_(i) = initState[jointNames_[i]];
        jointNamesStr += jointNames_[i];
        if (i != jointNames_.size() - 1) jointNamesStr += ", ";
    }
    RCLCPP_INFO(rclcpp::get_logger("tron_rl_controller"), "hybridJointHandles jointNames: [%s]", jointNamesStr.c_str());

    defaultJointAngles_.resize(hybridJointHandles_.size());
    imuSensorHandles_ = robot_hw->get<hardware_interface::ImuSensorInterface>()->getHandle("limx_imu");
    auto contactInterface = robot_hw->get<robot_common::ContactSensorInterface>();

    // Subscribe to command velocity
    cmd_vel_sub_ = get_node()->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", rclcpp::SensorDataQoS(),
        std::bind(&TronRLController::cmdVelCallback, this, std::placeholders::_1)
    );

    return controller_interface::return_type::OK;
}

controller_interface::return_type TronRLController::starting(const rclcpp::Time & /*time*/) {
    for (size_t i = 0; i < hybridJointHandles_.size(); i++) {
        RCLCPP_INFO(rclcpp::get_logger("tron_rl_controller"), 
                    "starting hybridJointHandle: %f", hybridJointHandles_[i].getPosition());
        defaultJointAngles_[i] = hybridJointHandles_[i].getPosition();
    }

    standPercent_ += 1 / (standDuration_ * loopFrequency_);
    loopCount_ = 0;
    mode_ = Mode::STAND;

    return controller_interface::return_type::OK;
}

controller_interface::return_type TronRLController::update(
    const rclcpp::Time & /*time*/, 
    const rclcpp::Duration & /*period*/
) {
    switch (mode_) {
        case Mode::STAND:
            initJointAngles_(1, 0) = -0.9;
            initJointAngles_(5, 0) = 0.9;
            handleStandMode();
            break;
        case Mode::WALK:
            initJointAngles_(1, 0) = 0.0;
            initJointAngles_(5, 0) = 0.0;
            handleWalkMode();
            break;
    }

    loopCount_++;
    return controller_interface::return_type::OK;
}

// Handle walking mode
void TronRLController::handleWalkMode() {
    TicToc dida;
  // Compute observation & actions
    if (robotCfg_.controlCfg.decimation == 0) {
        RCLCPP_ERROR(rclcpp::get_logger("tron_rl_controller"), "Error robotCfg_.controlCfg.decimation");
        return;
    }

    if (loopCount_ % robotCfg_.controlCfg.decimation == 0) {
        computeObservation();
        computeEncoder();
        computeActions();

        scalar_t actionMin = -robotCfg_.rlCfg.clipActions;
        scalar_t actionMax = robotCfg_.rlCfg.clipActions;
        std::transform(actions_.begin(), actions_.end(), actions_.begin(),
                       [actionMin, actionMax](scalar_t x) { return std::max(actionMin, std::min(actionMax, x)); });
    }

    vector_t jointPos(hybridJointHandles_.size()), jointVel(hybridJointHandles_.size());
    for (size_t i = 0; i < hybridJointHandles_.size(); i++) {
        jointPos(i) = hybridJointHandles_[i].getPosition();
        jointVel(i) = hybridJointHandles_[i].getVelocity();
    }

    int wheel_L_idx = rl_type_ == "isaacgym" ? 3 : 6;
    int wheel_R_idx = 7;

    for (size_t i = 0; i < hybridJointHandles_.size(); i++) {
        if (i != wheel_L_idx && i != wheel_R_idx) {
            scalar_t actionMin = jointPos(i) - initJointAngles_(i, 0) +
                (robotCfg_.controlCfg.damping * jointVel(i) - robotCfg_.controlCfg.user_torque_limit) / robotCfg_.controlCfg.stiffness;
            scalar_t actionMax = jointPos(i) - initJointAngles_(i, 0) +
                (robotCfg_.controlCfg.damping * jointVel(i) + robotCfg_.controlCfg.user_torque_limit) / robotCfg_.controlCfg.stiffness;
            actions_[i] = std::max(actionMin / robotCfg_.controlCfg.action_scale_pos,
                                   std::min(actionMax / robotCfg_.controlCfg.action_scale_pos, (scalar_t)actions_[i]));
            scalar_t pos_des = actions_[i] * robotCfg_.controlCfg.action_scale_pos + initJointAngles_(i, 0);
            hybridJointHandles_[i].setCommand(pos_des, 0, robotCfg_.controlCfg.stiffness, robotCfg_.controlCfg.damping, 0, 2);
            lastActions_(i, 0) = actions_[i];
        } else {
            scalar_t actionMin = (jointVel(i) - wheelJointTorqueLimit_ / wheelJointDamping_);
            scalar_t actionMax = (jointVel(i) + wheelJointTorqueLimit_ / wheelJointDamping_);
            lastActions_(i, 0) = actions_[i];
            actions_[i] = std::max(actionMin / wheelJointDamping_, std::min(actionMax / wheelJointDamping_, (scalar_t)actions_[i]));
            scalar_t velocity_des = actions_[i] * wheelJointDamping_;
            hybridJointHandles_[i].setCommand(0, velocity_des, 0, wheelJointDamping_, 0, 0);
        }
    }
}

void TronRLController::handleStandMode() {
    int wheel_L_idx = rl_type_ == "isaacgym" ? 3 : 6;
    int wheel_R_idx = 7;

    if (standPercent_ < 1) {
        for (int j = 0; j < hybridJointHandles_.size(); j++) {
            if (j != wheel_L_idx && j != wheel_R_idx) {
                scalar_t pos_des = defaultJointAngles_[j] * (1 - standPercent_) + initJointAngles_[j] * standPercent_;
                hybridJointHandles_[j].setCommand(pos_des, 0, robotCfg_.controlCfg.stiffness,
                                                  robotCfg_.controlCfg.damping, 0, 2);
            } else {
                hybridJointHandles_[j].setCommand(0, 0.0, 0, wheelJointDamping_, 0, 0);
            }
        }
        standPercent_ += 3 / (standDuration_ * loopFrequency_);
    } else {
        mode_ = Mode::WALK;
    }
}


bool TronRLController::loadModel() {
  auto logger = this->get_node()->get_logger();

  // Load ONNX models for policy, encoder, and gait generator.
  std::string policyModelPath, encoderModelPath;
  if (!this->get_node()->get_parameter("/policyFile", policyModelPath)) {
    RCLCPP_ERROR(logger, "Failed to retrieve policy path from parameters!");
    return false;
  }
  if (!this->get_node()->get_parameter("/encoderFile", encoderModelPath)) {
    RCLCPP_ERROR(logger, "Failed to retrieve encoder path from parameters!");
    return false;
  }

  // Create ONNX environment
  onnxEnvPtr_.reset(new Ort::Env(ORT_LOGGING_LEVEL_WARNING, "PointFootOnnxController"));

  Ort::SessionOptions sessionOptions;
  sessionOptions.SetIntraOpNumThreads(1);
  sessionOptions.SetInterOpNumThreads(1);

  Ort::AllocatorWithDefaultOptions allocator;

  // Policy session
  RCLCPP_INFO(logger, "Loading policy from: %s", policyModelPath.c_str());
  policySessionPtr_ = std::make_unique<Ort::Session>(*onnxEnvPtr_, policyModelPath.c_str(), sessionOptions);
  policyInputNames_.clear();
  policyOutputNames_.clear();
  policyInputShapes_.clear();
  policyOutputShapes_.clear();
  for (size_t i = 0; i < policySessionPtr_->GetInputCount(); i++) {
    policyInputNames_.push_back(policySessionPtr_->GetInputName(i, allocator));
    policyInputShapes_.push_back(policySessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
    RCLCPP_INFO(logger, "GetInputName: %s", policySessionPtr_->GetInputName(i, allocator));
    std::vector<int64_t> shape = policySessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
    std::string shapeString;
    for (size_t j = 0; j < shape.size(); ++j) {
      shapeString += std::to_string(shape[j]);
      if (j != shape.size() - 1) shapeString += ", ";
    }
    RCLCPP_INFO(logger, "Shape: [%s]", shapeString.c_str());
  }
  for (size_t i = 0; i < policySessionPtr_->GetOutputCount(); i++) {
    policyOutputNames_.push_back(policySessionPtr_->GetOutputName(i, allocator));
    policyOutputShapes_.push_back(policySessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
    RCLCPP_INFO(logger, "GetOutputName: %s", policySessionPtr_->GetOutputName(i, allocator));
    std::vector<int64_t> shape = policySessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
    std::string shapeString;
    for (size_t j = 0; j < shape.size(); ++j) {
      shapeString += std::to_string(shape[j]);
      if (j != shape.size() - 1) shapeString += ", ";
    }
    RCLCPP_INFO(logger, "Shape: [%s]", shapeString.c_str());
  }

  // Encoder session
  RCLCPP_INFO(logger, "Loading encoder from: %s", encoderModelPath.c_str());
  encoderSessionPtr_ = std::make_unique<Ort::Session>(*onnxEnvPtr_, encoderModelPath.c_str(), sessionOptions);
  encoderInputNames_.clear();
  encoderOutputNames_.clear();
  encoderInputShapes_.clear();
  encoderOutputShapes_.clear();
  for (size_t i = 0; i < encoderSessionPtr_->GetInputCount(); i++) {
    encoderInputNames_.push_back(encoderSessionPtr_->GetInputName(i, allocator));
    encoderInputShapes_.push_back(encoderSessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
    RCLCPP_INFO(logger, "GetInputName: %s", encoderSessionPtr_->GetInputName(i, allocator));
    std::vector<int64_t> shape = encoderSessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
    std::string shapeString;
    for (size_t j = 0; j < shape.size(); ++j) {
      shapeString += std::to_string(shape[j]);
      if (j != shape.size() - 1) shapeString += ", ";
    }
    RCLCPP_INFO(logger, "Shape: [%s]", shapeString.c_str());
  }
  for (size_t i = 0; i < encoderSessionPtr_->GetOutputCount(); i++) {
    encoderOutputNames_.push_back(encoderSessionPtr_->GetOutputName(i, allocator));
    encoderOutputShapes_.push_back(encoderSessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
    RCLCPP_INFO(logger, "GetOutputName: %s", encoderSessionPtr_->GetOutputName(i, allocator));
    std::vector<int64_t> shape = encoderSessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
    std::string shapeString;
    for (size_t j = 0; j < shape.size(); ++j) {
      shapeString += std::to_string(shape[j]);
      if (j != shape.size() - 1) shapeString += ", ";
    }
    RCLCPP_INFO(logger, "Shape: [%s]", shapeString.c_str());
  }

  RCLCPP_INFO(logger, "Successfully loaded ONNX models!");
  return true;
}

bool TronRLController::loadRLCfg() {
  auto logger = this->get_node()->get_logger();
  auto &initState = robotCfg_.initState;
  auto &controlCfg = robotCfg_.controlCfg;
  auto &obsScales = robotCfg_.rlCfg.obsScales;

  try {
    int error = 0;
    // Joint names
    if (rl_type_ == "isaacgym") {
      error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/joint_names_gym", jointNames_));
    } else {
      error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/joint_names_lab", jointNames_));
    }

    // Load initial joint states and control parameters
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/abad_L_Joint", initState["abad_L_Joint"]));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/hip_L_Joint", initState["hip_L_Joint"]));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/knee_L_Joint", initState["knee_L_Joint"]));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/abad_R_Joint", initState["abad_R_Joint"]));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/hip_R_Joint", initState["hip_R_Joint"]));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/knee_R_Joint", initState["knee_R_Joint"]));

    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/stand_mode/stand_duration", standDuration_));
    error += static_cast<int>(!this->get_node()->get_parameter("/robot_hw/loop_frequency", loopFrequency_));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/control/stiffness", controlCfg.stiffness));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/control/damping", controlCfg.damping));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/control/action_scale_pos", controlCfg.action_scale_pos));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/control/decimation", controlCfg.decimation));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/control/user_torque_limit", controlCfg.user_torque_limit));

    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/normalization/clip_scales/clip_observations", robotCfg_.rlCfg.clipObs));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/normalization/clip_scales/clip_actions", robotCfg_.rlCfg.clipActions));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/normalization/obs_scales/lin_vel", obsScales.linVel));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/normalization/obs_scales/ang_vel", obsScales.angVel));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/normalization/obs_scales/dof_pos", obsScales.dofPos));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/normalization/obs_scales/dof_vel", obsScales.dofVel));

    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/size/actions_size", actionsSize_));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/size/observations_size", observationSize_));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/size/obs_history_length", obsHistoryLength_));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/size/encoder_output_size", encoderOutputSize_));

    // IMU offsets
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/imu_orientation_offset/yaw", imu_orientation_offset[0]));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/imu_orientation_offset/pitch", imu_orientation_offset[1]));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/imu_orientation_offset/roll", imu_orientation_offset[2]));

    // User command scales
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/user_cmd_scales/lin_vel_x", robotCfg_.userCmdCfg.linVel_x));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/user_cmd_scales/lin_vel_y", robotCfg_.userCmdCfg.linVel_y));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/user_cmd_scales/ang_vel_yaw", robotCfg_.userCmdCfg.angVel_yaw));

    // Wheel joints
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/wheel_R_Joint", initState["wheel_R_Joint"]));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/init_state/default_joint_angle/wheel_L_Joint", initState["wheel_L_Joint"]));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/control/wheel_joint_damping", wheelJointDamping_));
    error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/control/wheel_joint_torque_limit", wheelJointTorqueLimit_));

    if (rl_type_ == "isaacgym") {
      error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/size/jointpos_idxs_gym", jointPosIdxs_));
    } else {
      error += static_cast<int>(!this->get_node()->get_parameter("/PointfootCfg/size/jointpos_idxs_lab", jointPosIdxs_));
    }

    if (error) RCLCPP_ERROR(logger, "Load parameters from ROS parameter server error!!!");
    if (standDuration_ <= 0.5) RCLCPP_ERROR(logger, "standDuration_ must be larger than 0.5!!!");

    encoderInputSize_ = obsHistoryLength_ * observationSize_;
    robotCfg_.print(logger);

    // Resize vectors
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
    ROS_ERROR("Error in the PointfootCfg: %s", e.what());
    return false;
  }

  return true;
}

void TronRLController::computeObservation() {
  auto logger = this->get_node()->get_logger();

  // Get IMU orientation
  Eigen::Quaterniond q_wi;
  for (size_t i = 0; i < 4; ++i) {
    q_wi.coeffs()(i) = imuSensorHandles_.getOrientation()[i];
  }

  // Convert quaternion to ZYX Euler angles and calculate inverse rotation matrix
  vector3_t zyx = quatToZyx(q_wi);
  matrix_t inverseRot = getRotationMatrixFromZyxEulerAngles(zyx).inverse();

  // Define gravity vector and project it to the body frame
  vector3_t gravityVector(0, 0, -1);
  vector3_t projectedGravity(inverseRot * gravityVector);

  // Get base angular velocity and apply orientation offset
  vector3_t baseAngVel(imuSensorHandles_.getAngularVelocity()[0], imuSensorHandles_.getAngularVelocity()[1],
                       imuSensorHandles_.getAngularVelocity()[2]);
  vector3_t _zyx(imu_orientation_offset[0], imu_orientation_offset[1], imu_orientation_offset[2]);
  matrix_t rot = getRotationMatrixFromZyxEulerAngles(_zyx);
  baseAngVel = rot * baseAngVel;
  projectedGravity = rot * projectedGravity;

  // Get initial state of joints
  auto &initState = robotCfg_.initState;
  vector_t jointPos(initState.size());
  vector_t jointVel(initState.size());
  for (size_t i = 0; i < hybridJointHandles_.size(); ++i) {
    jointPos(i) = hybridJointHandles_[i].getPosition();
    jointVel(i) = hybridJointHandles_[i].getVelocity();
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

  if (isfirstRecObs_) {
    int64_t inputSize = std::accumulate(encoderInputShapes_[0].begin(), encoderInputShapes_[0].end(),
                                        static_cast<int64_t>(1), std::multiplies<int64_t>());
    proprioHistoryBuffer_.resize(inputSize);
    for (size_t i = 0; i < obsHistoryLength_; i++) {
        proprioHistoryBuffer_.segment(i * observationSize_, observationSize_) = obs.cast<tensor_element_t>();
    }
    isfirstRecObs_ = false;
  }

  proprioHistoryBuffer_.head(proprioHistoryBuffer_.size() - observationSize_) =
      proprioHistoryBuffer_.tail(proprioHistoryBuffer_.size() - observationSize_);
  proprioHistoryBuffer_.tail(observationSize_) = obs.cast<tensor_element_t>();

  // Update observation, scaled commands, and proprioceptive history vector
  for (size_t i = 0; i < obs.size(); i++) {
    observations_[i] = static_cast<tensor_element_t>(obs(i));
  }
  for (size_t i = 0; i < scaled_commands_.size(); i++) {
    scaled_commands_[i] = static_cast<tensor_element_t>(scaled_commands(i));
  }
  for (size_t i = 0; i < proprioHistoryBuffer_.size(); i++) {
    proprioHistoryVector_[i] = static_cast<tensor_element_t>(proprioHistoryBuffer_(i));
  }

  // Limit observation range
  scalar_t obsMin = -robotCfg_.rlCfg.clipObs;
  scalar_t obsMax = robotCfg_.rlCfg.clipObs;
  std::transform(observations_.begin(), observations_.end(), observations_.begin(),
                 [obsMin, obsMax](scalar_t x){ return std::max(obsMin, std::min(obsMax, x)); });
}

void TronRLController::computeEncoder() {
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

  for (int i = 0; i < encoderOutputSize_; i++) {
      encoderOut_[i] = *(outputValues[0].GetTensorMutableData<tensor_element_t>() + i);
  }
}

void TronRLController::computeActions() {
  // Create input tensor object
  Ort::MemoryInfo memoryInfo = Ort::MemoryInfo::CreateCpu(OrtAllocatorType::OrtArenaAllocator,
                                                          OrtMemType::OrtMemTypeDefault);

  std::vector<Ort::Value> inputValues;
  std::vector<tensor_element_t> combined_obs;
  for (const auto &item : encoderOut_) combined_obs.push_back(item);
  for (const auto &item : observations_) combined_obs.push_back(item);
  for (int i = 0; i < scaled_commands_.size(); i++) combined_obs.push_back(scaled_commands_[i]);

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

// Command callback
void TronRLController::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
  commands_(0) = std::clamp(msg->linear.x, -1.0, 1.0);
  commands_(1) = std::clamp(msg->linear.y, -1.0, 1.0);
  commands_(2) = std::clamp(msg->angular.z, -1.0, 1.0);
}

}  // namespace tron_rl_controller
