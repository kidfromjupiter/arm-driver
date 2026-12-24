//============ Copyright (c) Valve Corporation, All rights reserved.
//============
#pragma once

#include <array>
#include <atomic>
#include <string>
#include <thread>

#include "openvr_driver.h"

enum MyComponent { button, MyComponent_MAX };

// to store shoulder offsets. These will be populated from the vrsettings on
// launch
typedef struct {
  float x;
  float y;
  float z;

} offsets_t;

//-----------------------------------------------------------------------------
// Purpose: Represents a single tracked device in the system.
// What this device actually is (controller, hmd) depends on the
// properties you set within the device (see implementation of Activate)
//-----------------------------------------------------------------------------
class ArmControllerDeviceDriver : public vr::ITrackedDeviceServerDriver {
 public:
  ArmControllerDeviceDriver(vr::ETrackedControllerRole role);

  vr::EVRInitError Activate(uint32_t unObjectId) override;

  void EnterStandby() override;

  void* GetComponent(const char* pchComponentNameAndVersion) override;

  void DebugRequest(const char* pchRequest, char* pchResponseBuffer,
                    uint32_t unResponseBufferSize) override;

  vr::DriverPose_t GetPose() override;

  void Deactivate() override;

  // ----- Functions we declare ourselves below -----
  const std::string& GetSerialNumber();

  void PoseUpdateCallback(const vr::DriverPose_t& newPose,
                          uint32_t unPoseStructSize, bool pressed);

 private:
  std::atomic<vr::TrackedDeviceIndex_t> controller_index_;

  vr::ETrackedControllerRole controller_role_;

  std::string controller_model_number_;
  std::string controller_serial_number_;

  std::array<vr::VRInputComponentHandle_t, MyComponent_MAX> input_handles_;

  std::atomic<bool> is_active_;
  offsets_t offset;
};
