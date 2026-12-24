#include <WS2tcpip.h>
#include <WinSock2.h>

#include <cstring>
#include <iostream>
#include <string>
#include <system_error>

#include "reader.h"

class WindowsReader final : public BaseReader {
 public:
  WindowsReader();
  void Read(const std::function<void(const vr::DriverPose_t&, uint32_t, bool)>&
                right_pose_update_cb,
            const std::function<void(const vr::DriverPose_t&, uint32_t, bool)>&
                left_pose_update_cb) override;

  ~WindowsReader() {
    closesocket(s);
    WSACleanup();
  }

 private:
  WSAData data;
  sockaddr_in dest;
  sockaddr_in add;
  SOCKET s = INVALID_SOCKET;
  int ret;
};
