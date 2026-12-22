#include <cassert>
#include <memory>
#include <cstdint>
#include <functional>
#include <netinet/in.h>

#include "driverlog.h"
#include "openvr_driver.h"
#include "wire_format.h"

class BaseReader {
 public:
  // Should be used to setup the serial port with the necessary paths
  BaseReader() {};

  void Read(const std::function<void(const vr::DriverPose_t&,
                                     uint32_t)>& right_pose_update_cb,
            const std::function<void(const vr::DriverPose_t&,
                                     uint32_t)>& left_pose_update_cb) {
    while (true) {
      packet_format_t packet;
      recv(fd, &packet, sizeof(packet), 0);
      if (packet.side == 0){
        vr::DriverPose_t pose {
            .qWorldFromDriverRotation = {1,0,0,0},
            .qDriverFromHeadRotation = {1,0,0,0},
            .vecPosition = {packet.x, packet.y, packet.z},
            .qRotation = {packet.qw, packet.qx,packet.qy,packet.qz},
            .result = vr::TrackingResult_Running_OK,
            .poseIsValid = true,
            .deviceIsConnected = true,
            
        };
        right_pose_update_cb(pose, sizeof(pose));
      }
    }
  };

  // factory pattern
  static std::unique_ptr<BaseReader> create(const char* path);

  int fd;
};
