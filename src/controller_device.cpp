#include "controller_device.h"

#include <string>

#include "openvr_driver.h"

ArmControllerDeviceDriver::ArmControllerDeviceDriver(
    vr::ETrackedControllerRole role) {
  is_active_ = true;
  controller_role_ = role;
  if (role == vr::TrackedControllerRole_LeftHand) {
    controller_serial_number_ = std::string("S0");
    controller_model_number_ = std::string("M0");
  }
  controller_serial_number_ = std::string("S1");
  controller_model_number_ = std::string("M0");
};

const std::string& ArmControllerDeviceDriver::GetSerialNumber() {
  return controller_serial_number_;
}

