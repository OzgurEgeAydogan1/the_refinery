// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#ifndef _LIMX_CONTACT_SENSOR_INTERFACE_H_
#define _LIMX_CONTACT_SENSOR_INTERFACE_H_

#include <cassert>
#include <string>
#include <stdexcept>
#include <map>
#include <vector>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>

namespace robot_common {

  // Class representing a handle for a contact sensor in ROS2
  class ContactSensorHandle {
  public:
    // Default constructor.
    ContactSensorHandle() = default;

    // Constructor with parameters.
    ContactSensorHandle(const std::string& name, const double* is_contact)
      : name_(name), is_contact_(is_contact) {
      // Check if the pointer is null.
      if (is_contact == nullptr) {
        throw std::runtime_error(
          "Cannot create handle '" + name + "'. is_contact pointer is null.");
      }
    }

    // Getter function for the name of the contact sensor.
    const std::string& getName() const {
      return name_;
    }

    // Function to check if the contact sensor is in contact.
    bool isContact() const {
      // Ensure that the pointer is not null and return its value.
      assert(is_contact_);
      return *is_contact_ > 0.5;  // Convert double to bool with threshold
    }

    // Get raw contact value
    double getContactValue() const {
      assert(is_contact_);
      return *is_contact_;
    }

  private:
    std::string name_;            // Name of the contact sensor.
    const double* is_contact_{nullptr};  // Pointer to a double indicating contact force/state
  };

  // Interface for managing contact sensors in ROS2
  class ContactSensorInterface {
  public:
    ContactSensorInterface() = default;
    virtual ~ContactSensorInterface() = default;

    // Register a contact sensor
    void registerHandle(const ContactSensorHandle& handle) {
      const std::string& name = handle.getName();
      if (contact_sensor_map_.find(name) != contact_sensor_map_.end()) {
        throw std::runtime_error(
          "Contact sensor '" + name + "' already registered.");
      }
      contact_sensor_map_[name] = handle;
    }

    // Get a contact sensor handle by name
    ContactSensorHandle getHandle(const std::string& name) {
      auto it = contact_sensor_map_.find(name);
      if (it == contact_sensor_map_.end()) {
        throw std::runtime_error(
          "Contact sensor '" + name + "' not found.");
      }
      return it->second;
    }

    // Get all registered sensor names
    std::vector<std::string> getNames() const {
      std::vector<std::string> names;
      for (const auto& pair : contact_sensor_map_) {
        names.push_back(pair.first);
      }
      return names;
    }

  private:
    std::map<std::string, ContactSensorHandle> contact_sensor_map_;
  };

}  // namespace robot_common

#endif // _LIMX_CONTACT_SENSOR_INTERFACE_H_