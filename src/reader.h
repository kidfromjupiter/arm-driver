#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>

#include "controller_device.h"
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
      usb_wire_format_t packet;
      size_t received = 0;

      // trying to read the 4 magic bytes
      uint8_t buf[4];
      bool found = false;

      while (!found) {
        while (received < sizeof(buf)) {
          ssize_t n = fread(buf + received, sizeof(uint8_t),
                            sizeof(buf) - received, fd);
          if (n < 0) {
            if (errno == EINTR) continue;
            perror("read");
            break;
          }
          if (n == 0) break;
          received += (size_t)n;
        }

        assert(received == sizeof(buf));

        uint8_t magic[4] = {MAGIC};
        if (memcmp(buf, magic, sizeof(buf)) == 0) {
          found = true;
        } else {
          memmove(buf, buf + 1, sizeof(buf) - 1);
          received = sizeof(buf) - 1;
        }
      }

      // already read the magic bytes
      received = 4;
      memcpy(packet.magic, buf, sizeof(buf));

      while (received < sizeof packet) {
        ssize_t n = fread((unsigned char*)&packet + received, sizeof(uint8_t),
                          sizeof(packet) - received, fd);

        if (n < 0) {
          if (errno == EINTR) continue;
          perror("read");
          break;
        }
        if (n == 0) break;

        received += (size_t)n;
      }

      if (received == sizeof packet) {
        // process and call correct callback here
        printf("%i\n", packet.packet.sequence_number);
      }
    }
  };

  // factory pattern
  static std::unique_ptr<BaseReader> create(const char* path);

  FILE* fd;
};
