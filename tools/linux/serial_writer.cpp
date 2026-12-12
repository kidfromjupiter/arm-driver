#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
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

#define MAGIC 0x12, 0xAB, 0xCD, 0xEF

typedef struct {
  uint8_t magic[4] = {MAGIC};
  multi_sensor_packet_t packet;
  bool side;
} usb_wire_format_t;


float random_val() { return (float)random() / ((1LL << 31) - 1); }

int main() {
  int master, slave;

  struct termios settings;
  if (openpty(&master, &slave, NULL, NULL, NULL) == -1 ||
      tcgetattr(slave, &settings) == -1) {
    perror("PTY open error");
    return 1;
  }

  cfmakeraw(&settings);
  if (tcsetattr(slave, TCSANOW, &settings) == -1) {
    perror("Couldn't set slave settings");
    return 1;
  }
  const char* name = ttyname(slave);
  printf("Opened tty: %s\n", name);
  fflush(stdout);

  int k = 0;
  while (true) {
    sensor_values_t sensors[3];

    for (int i = 0; i < 3; i++) {
      sensor_values_t s{
          .q0 = random_val(),
          .q1 = random_val(),
          .q2 = random_val(),
          .q3 = random_val(),
          .accel_x = random_val(),
          .accel_y = random_val(),
          .accel_z = random_val(),
      };
      sensors[i] = s;
    }

    multi_sensor_packet_t packet{.packet_type = 1,
                                 .button_pressed = 1,
                                 .sensor_count = 3,
                                 .sequence_number = (uint32_t)k++};
    memcpy(&packet.sensors, sensors, sizeof(sensors));
    usb_wire_format_t wire_packet{
        .packet = packet,
        .side = 1,
    };
    write(master, &wire_packet, sizeof(wire_packet));
    printf("written: %i\n", k);
    fflush(stdout);
  }
  return 0;
}
