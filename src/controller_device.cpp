#include "controller_device.h"

#include <string>

#include "driverlog.h"
#include "openvr_driver.h"
#include <chrono>

// ie "<my_driver>_<section>" to avoid collisions
static const char *arm_controller_main_settings_section = "driver_armcontroller";

// Individual right/left hand settings sections
static const char *arm_controller_right_settings_section = "driver_armcontroller_right_controller_offset";
static const char *arm_controller_left_settings_section = "driver_armcontroller_left_controller_offset";

ArmControllerDeviceDriver::ArmControllerDeviceDriver(
    vr::ETrackedControllerRole role) {
  is_active_ = false;
  controller_role_ = role;
  if (role == vr::TrackedControllerRole_LeftHand) {
    controller_serial_number_ = std::string("ArmController_Left");
    offset.x = vr::VRSettings()->GetFloat(arm_controller_left_settings_section, "x");
    offset.y = vr::VRSettings()->GetFloat(arm_controller_left_settings_section, "y");
    offset.z = vr::VRSettings()->GetFloat(arm_controller_left_settings_section, "z");
    
  }else{
    controller_serial_number_ = std::string("ArmController_Right");
    offset.x = vr::VRSettings()->GetFloat(arm_controller_right_settings_section, "x");
    offset.y = vr::VRSettings()->GetFloat(arm_controller_right_settings_section, "y");
    offset.z = vr::VRSettings()->GetFloat(arm_controller_right_settings_section, "z");
  }
  
  controller_model_number_ = std::string("M0");
};

vr::EVRInitError ArmControllerDeviceDriver::Activate( uint32_t unObjectId )
{
  controller_index_ = unObjectId;

  //Created a container to store the VR properties (Cuz this is how openvr retards do)
  vr::PropertyContainerHandle_t container = vr::VRProperties()->TrackedDeviceToPropertyContainer(controller_index_);

  vr::VRProperties()->SetStringProperty( container, vr::Prop_ModelNumber_String, controller_model_number_.c_str() );
  vr::VRProperties()->SetInt32Property( container, vr::Prop_ControllerRoleHint_Int32, controller_role_ );
  
  vr::VRProperties()->SetStringProperty(
      container,
      vr::Prop_InputProfilePath_String,
      "{armdriver}/input/armdriver_profile.json"
  );

  vr::VRProperties()->SetStringProperty(
      container,
      vr::Prop_ControllerType_String,
      "armdriver_controller"
  );

  vr::VRProperties()->SetStringProperty(container, vr::Prop_RenderModelName_String, "{armdriver}/armdriver");

  if (vr::VRDriverInput()->CreateBooleanComponent(container, "/input/trigger/click", &input_handles_[button]) != vr::VRInputError_None)
    return vr::VRInitError_Driver_Unknown;
  is_active_ = true;
  return vr::VRInitError_None;
}


void *ArmControllerDeviceDriver::GetComponent( const char *pchComponentNameAndVersion )
{
	return nullptr;
}

void ArmControllerDeviceDriver::DebugRequest( const char *pchRequest, char *pchResponseBuffer, uint32_t unResponseBufferSize )
{
	if ( unResponseBufferSize >= 1 )
		pchResponseBuffer[ 0 ] = 0;
}

void ArmControllerDeviceDriver::EnterStandby()
{

}

void ArmControllerDeviceDriver::Deactivate()
{
  is_active_ = false;
  controller_index_ = vr::k_unTrackedDeviceIndexInvalid;
  
}

vr::DriverPose_t ArmControllerDeviceDriver::GetPose()
{
  vr::DriverPose_t pose = { 0 };

  pose.qWorldFromDriverRotation.w = 1.f;
	pose.qDriverFromHeadRotation.w = 1.f;
  pose.qRotation.w = 1.f;


  pose.vecPosition[0] = -0.2;
  pose.vecPosition[1] = 1.0;
  pose.vecPosition[2] = 0.5;

  pose.poseIsValid = true;
  pose.deviceIsConnected = true;
  pose.result = vr::TrackingResult_Running_OK;

  return pose;

}


void ArmControllerDeviceDriver::PoseUpdateCallback(const vr::DriverPose_t & newPose, uint32_t unPoseStructSize, bool pressed )
{
  if (is_active_){
    vr::VRDriverInput()->UpdateBooleanComponent(input_handles_[button], pressed, 0);

		vr::VRServerDriverHost()->TrackedDevicePoseUpdated( controller_index_, newPose, unPoseStructSize);
  }
}



const std::string& ArmControllerDeviceDriver::GetSerialNumber() {
  
  return controller_serial_number_;
}

