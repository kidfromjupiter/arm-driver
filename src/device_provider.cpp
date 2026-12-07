#include "device_provider.h"
#include "controller_device.h"
#include "driverlog.h"


//-----------------------------------------------------------------------------
// Purpose: This is called by vrserver after it receives a pointer back from
// HmdDriverFactory. You should do your resources allocations here (**not** in
// the constructor).
//-----------------------------------------------------------------------------
vr::EVRInitError DeviceProvider::Init(vr::IVRDriverContext* pDriverContext) {
  // We need to initialise our driver context to make calls to the server.
  // OpenVR provides a macro to do this for us.
  VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

  // Let's add our controllers to the system.
  // First, we need to actually instantiate our controller devices.
  // We made the constructor take in a controller role, so let's pass their
  // respective roles in.
  left_controller_device_ = std::make_unique<ArmControllerDeviceDriver>(
      vr::TrackedControllerRole_LeftHand);
  right_controller_device_ = std::make_unique<ArmControllerDeviceDriver>(
      vr::TrackedControllerRole_RightHand);

  // Now we need to tell vrserver about our controllers.
  // The first argument is the serial number of the device, which must be unique
  // across all devices. We get it from our driver settings when we instantiate,
  // And can pass it out of the function with MyGetSerialNumber().
  // Let's add the left hand controller first (there isn't a specific order).
  // make sure we actually managed to create the device.
  // TrackedDeviceAdded returning true means we have had our device added to
  // SteamVR.
  if (!vr::VRServerDriverHost()->TrackedDeviceAdded(
          left_controller_device_->MyGetSerialNumber().c_str(),
          vr::TrackedDeviceClass_Controller,
          left_controller_device_.get())) {
    DriverLog("Failed to create left controller device!");
    // We failed? Return early.
    return vr::VRInitError_Driver_Unknown;
  }

  // Now, the right hand
  // Make sure we actually managed to create the device.
  // TrackedDeviceAdded returning true means we have had our device added to
  // SteamVR.
  if (!vr::VRServerDriverHost()->TrackedDeviceAdded(
          right_controller_device_->MyGetSerialNumber().c_str(),
          vr::TrackedDeviceClass_Controller,
          right_controller_device_.get())) {
    DriverLog("Failed to create right controller device!");
    // We failed? Return early.
    return vr::VRInitError_Driver_Unknown;
  }

  return vr::VRInitError_None;
}

//-----------------------------------------------------------------------------
// Purpose: Tells the runtime which version of the API we are targeting.
// Helper variables in the header you're using contain this information, which
// can be returned here.
//-----------------------------------------------------------------------------
const char* const* DeviceProvider::GetInterfaceVersions() {
  return vr::k_InterfaceVersions;
}

//-----------------------------------------------------------------------------
// Purpose: This function is deprecated and never called. But, it must still be
// defined, or we can't compile.
//-----------------------------------------------------------------------------
bool DeviceProvider::ShouldBlockStandbyMode() { return false; }

//-----------------------------------------------------------------------------
// Purpose: This is called in the main loop of vrserver.
// Drivers *can* do work here, but should ensure this work is relatively
// inexpensive. A good thing to do here is poll for events from the runtime or
// applications
//-----------------------------------------------------------------------------
void DeviceProvider::RunFrame() {
  // call our devices to run a frame
  if (left_controller_device_ != nullptr) {
    left_controller_device_->MyRunFrame();
  }

  if (right_controller_device_ != nullptr) {
    right_controller_device_->MyRunFrame();
  }

  // Now, process events that were submitted for this frame.
  vr::VREvent_t vrevent{};
  while (vr::VRServerDriverHost()->PollNextEvent(&vrevent,
                                                 sizeof(vr::VREvent_t))) {
    if (left_controller_device_ != nullptr) {
      left_controller_device_->MyProcessEvent(vrevent);
    }

    if (right_controller_device_ != nullptr) {
      right_controller_device_->MyProcessEvent(vrevent);
    }
  }
}

//-----------------------------------------------------------------------------
// Purpose: This function is called when the system enters a period of
// inactivity. The devices might want to turn off their displays or go into a
// low power mode to preserve them.
//-----------------------------------------------------------------------------
void DeviceProvider::EnterStandby() {}

//-----------------------------------------------------------------------------
// Purpose: This function is called after the system has been in a period of
// inactivity, and is waking up again. Turn back on the displays or devices
// here.
//-----------------------------------------------------------------------------
void DeviceProvider::LeaveStandby() {}

//-----------------------------------------------------------------------------
// Purpose: This function is called just before the driver is unloaded from
// vrserver. Drivers should free whatever resources they have acquired over the
// session here. Any calls to the server is guaranteed to be valid before this,
// but not after it has been called.
//-----------------------------------------------------------------------------
void DeviceProvider::Cleanup() {
  // Our controller devices will have already deactivated. Let's now destroy
  // them.
  right_controller_device_ = nullptr;
}
