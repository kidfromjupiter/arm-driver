#pragma once

#include "controller_device.h"
#include "openvr_driver.h"
#include "reader.h"

class DeviceProvider : public vr::IServerTrackedDeviceProvider {
 public:
  // Inherited via IServerTrackedDeviceProvider
  vr::EVRInitError Init(vr::IVRDriverContext* pDriverContext) override;
  void Cleanup() override;
  const char* const* GetInterfaceVersions() override;
  void RunFrame() override;
  bool ShouldBlockStandbyMode() override;
  void EnterStandby() override;
  void LeaveStandby() override;

 private:
  std::unique_ptr<ArmControllerDeviceDriver> left_controller_device_;
  std::unique_ptr<ArmControllerDeviceDriver> right_controller_device_;
  std::unique_ptr<BaseReader> reader_;
  std::thread pose_update_thread_;
};
