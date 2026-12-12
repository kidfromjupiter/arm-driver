#include <cstdint>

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
