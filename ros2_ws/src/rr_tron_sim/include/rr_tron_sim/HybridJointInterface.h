// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#ifndef _LIMX_HYBRID_JOINT_INTERFACE_H_
#define _LIMX_HYBRID_JOINT_INTERFACE_H_

#include <cassert>
#include <string>
#include <map>
#include <vector>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>

namespace robot_common {

// Class defining a hybrid joint handle for ROS2
class HybridJointHandle {
 public:
  // Default constructor
  HybridJointHandle() = default;

  // Constructor with initialization
  HybridJointHandle(const std::string& name, const double* pos, const double* vel, const double* eff,
                   double* posDes, double* velDes, double* kp, double* kd, double* ff, uint8_t* mode)
      : name_(name), pos_(pos), vel_(vel), eff_(eff), posDes_(posDes), velDes_(velDes), kp_(kp), kd_(kd), ff_(ff), mode_(mode) {
    // Check for null pointers
    if (pos_ == nullptr) {
      throw std::runtime_error("Cannot create handle '" + name +
                               "'. Position data pointer is null.");
    }
    if (vel_ == nullptr) {
      throw std::runtime_error("Cannot create handle '" + name +
                               "'. Velocity data pointer is null.");
    }
    if (eff_ == nullptr) {
      throw std::runtime_error("Cannot create handle '" + name +
                               "'. Effort data pointer is null.");
    }
    if (posDes_ == nullptr) {
      throw std::runtime_error("Cannot create handle '" + name +
                               "'. Position desired data pointer is null.");
    }
    if (velDes_ == nullptr) {
      throw std::runtime_error("Cannot create handle '" + name +
                               "'. Velocity desired data pointer is null.");
    }
    if (kp_ == nullptr) {
      throw std::runtime_error("Cannot create handle '" + name + "'. Kp data pointer is null.");
    }
    if (kd_ == nullptr) {
      throw std::runtime_error("Cannot create handle '" + name + "'. Kd data pointer is null.");
    }
    if (ff_ == nullptr) {
      throw std::runtime_error("Cannot create handle '" + name +
                               "'. Feedforward data pointer is null.");
    }
  }

  // Get joint name
  const std::string& getName() const {
    return name_;
  }

  // Get current joint state
  double getPosition() const {
    assert(pos_);
    return *pos_;
  }

  double getVelocity() const {
    assert(vel_);
    return *vel_;
  }

  double getEffort() const {
    assert(eff_);
    return *eff_;
  }

  // Setter methods

  // Set the desired position
  void setPositionDesired(double cmd) {
    assert(posDes_);
    *posDes_ = cmd;
  }

  // Set the desired velocity
  void setVelocityDesired(double cmd) {
    assert(velDes_);
    *velDes_ = cmd;
  }

  // Set the proportional gain
  void setKp(double cmd) {
    assert(kp_);
    *kp_ = cmd;
  }

  // Set the derivative gain
  void setKd(double cmd) {
    assert(kd_);
    *kd_ = cmd;
  }

  // Set the feedforward term
  void setFeedforward(double cmd) {
    assert(ff_);
    *ff_ = cmd;
  }

  // Set the control mode
  void setMode(uint8_t cmd) {
    assert(mode_);
    *mode_ = cmd;
  }

  // Method to set all control parameters at once
  void setCommand(double pos_des, double vel_des, double kp, double kd, double ff, uint8_t mode) {
    setPositionDesired(pos_des);
    setVelocityDesired(vel_des);
    setKp(kp);
    setKd(kd);
    setFeedforward(ff);
    setMode(mode);
  }

  // Getter methods

  // Get the desired position
  double getPositionDesired() {
    assert(posDes_);
    return *posDes_;
  }

  // Get the desired velocity
  double getVelocityDesired() {
    assert(velDes_);
    return *velDes_;
  }

  // Get the proportional gain
  double getKp() {
    assert(kp_);
    return *kp_;
  }

  // Get the derivative gain
  double getKd() {
    assert(kd_);
    return *kd_;
  }

  // Get the feedforward term
  double getFeedforward() {
    assert(ff_);
    return *ff_;
  }

 private:
  std::string name_;        // Joint name
  // Pointers to joint state
  const double* pos_{nullptr};    // Pointer to current position
  const double* vel_{nullptr};    // Pointer to current velocity
  const double* eff_{nullptr};    // Pointer to current effort
  // Pointers to control parameters
  double* posDes_{nullptr}; // Pointer to desired position
  double* velDes_{nullptr}; // Pointer to desired velocity
  double* kp_{nullptr};     // Pointer to proportional gain
  double* kd_{nullptr};     // Pointer to derivative gain
  double* ff_{nullptr};     // Pointer to feedforward term
  uint8_t* mode_{nullptr};  // Pointer to control mode
};

// Class defining a hybrid joint interface for ROS2
class HybridJointInterface {
public:
  HybridJointInterface() = default;
  virtual ~HybridJointInterface() = default;

  // Register a hybrid joint handle
  void registerHandle(const HybridJointHandle& handle) {
    const std::string& name = handle.getName();
    if (hybrid_joint_map_.find(name) != hybrid_joint_map_.end()) {
      throw std::runtime_error(
        "Hybrid joint '" + name + "' already registered.");
    }
    hybrid_joint_map_[name] = handle;
  }

  // Get a hybrid joint handle by name
  HybridJointHandle getHandle(const std::string& name) {
    auto it = hybrid_joint_map_.find(name);
    if (it == hybrid_joint_map_.end()) {
      throw std::runtime_error(
        "Hybrid joint '" + name + "' not found.");
    }
    return it->second;
  }

  // Get all registered joint names
  std::vector<std::string> getNames() const {
    std::vector<std::string> names;
    for (const auto& pair : hybrid_joint_map_) {
      names.push_back(pair.first);
    }
    return names;
  }

private:
  std::map<std::string, HybridJointHandle> hybrid_joint_map_;
};

}  // namespace robot_common

#endif // _LIMX_HYBRID_JOINT_INTERFACE_H_