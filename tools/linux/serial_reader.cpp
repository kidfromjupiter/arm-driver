#include <errno.h>
#include <fcntl.h>
#include <unistd.h>

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

typedef struct {
  float q0, q1, q2, q3;
  float accel_x, accel_y, accel_z;
} sensor_values_t;

typedef struct {
  uint8_t packet_type;
  uint8_t button_pressed;
  uint8_t sensor_count;
  uint8_t reserved;
  uint32_t sequence_number;
  sensor_values_t sensors[3];
} multi_sensor_packet_t;

typedef struct {
  uint8_t magic[4];
  multi_sensor_packet_t packet;
  bool side;
} usb_wire_format_t;

#define MAGIC 0x12, 0xAB, 0xCD, 0xEF

int main() {
  FILE* fd = fopen("/dev/pts/4", "rb");
  if (!fd) {
    printf("Couldn't open port");
    return 0;
  }
  while (true) {
    usb_wire_format_t packet;
    size_t received = 0;

    // trying to read the 4 magic bytes
    uint8_t buf[4];
    bool found = false;

    while (!found) {
      while (received < sizeof(buf)) {
        ssize_t n =
            fread(buf + received, sizeof(uint8_t), sizeof(buf) - received, fd);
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
      printf("%i\n", packet.packet.sequence_number);
    }
  }
  return 0;
}
