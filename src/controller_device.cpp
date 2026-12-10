#include "controller_device.h"

#include <string>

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
    controller_serial_number_ = std::string("S0");
    offset.x = vr::VRSettings()->GetFloat(arm_controller_left_settings_section, "x");
    offset.y = vr::VRSettings()->GetFloat(arm_controller_left_settings_section, "y");
    offset.z = vr::VRSettings()->GetFloat(arm_controller_left_settings_section, "z");
    
  }else{
    controller_serial_number_ = std::string("S1");
    offset.x = vr::VRSettings()->GetFloat(arm_controller_right_settings_section, "x");
    offset.y = vr::VRSettings()->GetFloat(arm_controller_right_settings_section, "y");
    offset.z = vr::VRSettings()->GetFloat(arm_controller_right_settings_section, "z");
  }
  
  controller_model_number_ = std::string("M0");
};

vr::EVRInitError ArmControllerDeviceDriver::Activate( uint32_t unObjectId )
{
  is_active_ = true;
  controller_index_ = unObjectId;

  //Created a container to store the VR properties (Cuz this is how openvr retards do)
  vr::PropertyContainerHandle_t container = vr::VRProperties()->TrackedDeviceToPropertyContainer(controller_index_);

  vr::VRProperties()->SetStringProperty( container, vr::Prop_ModelNumber_String, controller_model_number_.c_str() );
  vr::VRProperties()->SetInt32Property( container, vr::Prop_ControllerRoleHint_Int32, controller_role_ );

  
  vr::VRDriverInput()->CreateBooleanComponent(container, "/input/a/click", &input_handles_[button]);

  pose_update_thread_ = std::thread(&ArmControllerDeviceDriver::PoseUpdateThread, this);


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
  if (is_active_.exchange(false) && pose_update_thread_.joinable()) {
     pose_update_thread_.join(); 
  }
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


void ArmControllerDeviceDriver::PoseUpdateThread()
{
	while ( is_active_ )
	{
		// Inform the vrserver that our tracked device's pose has updated, giving it the pose returned by our GetPose().
		vr::VRServerDriverHost()->TrackedDevicePoseUpdated( controller_index_, GetPose(), sizeof( vr::DriverPose_t ) );

		// Update our pose every five milliseconds.
		// In reality, you should update the pose whenever you have new data from your device.
		std::this_thread::sleep_for( std::chrono::milliseconds( 5 ) );
	}
}



const std::string& ArmControllerDeviceDriver::GetSerialNumber() {
  
  return controller_serial_number_;
}

