#include "windows_reader.h"

WindowsReader::WindowsReader() : BaseReader() {
  ret = WSAStartup(MAKEWORD(2, 2), &data);
  if (ret != 0)
    throw std::system_error(WSAGetLastError(), std::system_category(),
                            "WSAStartup Failed");

  s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (s == INVALID_SOCKET)
    throw std::system_error(WSAGetLastError(), std::system_category(),
                            "Error opening socket");

  add.sin_family = AF_INET;
  add.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  add.sin_port = htons(50000);

  ret = bind(s, reinterpret_cast<SOCKADDR*>(&add), sizeof(add));
  if (ret < 0)
    throw std::system_error(WSAGetLastError(), std::system_category(),
                            "Bind failed");
}

void WindowsReader::Read(
    const std::function<void(const vr::DriverPose_t&, uint32_t, bool)>&
        right_pose_update_cb,
    const std::function<void(const vr::DriverPose_t&, uint32_t, bool)>&
        left_pose_update_cb

) {
  char buffer[sizeof(packet_format_t)];

  while (true) {
    packet_format_t packet;
    int ret = recvfrom(s, buffer, sizeof(packet_format_t), 0, nullptr, nullptr);
    if (ret < 0)
      throw std::system_error(WSAGetLastError(), std::system_category(),
                              "recvfrom failed");

    if (ret != sizeof(packet_format_t)) {
      continue;
    }

    std::memcpy(&packet, buffer, sizeof(packet_format_t));

    if (packet.side == 0) {
      vr::DriverPose_t pose{
          .qWorldFromDriverRotation = {1, 0, 0, 0},
          .qDriverFromHeadRotation = {1, 0, 0, 0},
          .vecPosition = {packet.x, packet.y, packet.z},
          .qRotation = {packet.qw, packet.qx, packet.qy, packet.qz},
          .result = vr::TrackingResult_Running_OK,
          .poseIsValid = true,
          .deviceIsConnected = true,

      };
      right_pose_update_cb(pose, sizeof(pose), packet.button_pressed != 0);
    }
  }
}

std::unique_ptr<BaseReader> BaseReader::create(const char* path) {
  return std::make_unique<WindowsReader>();
}
