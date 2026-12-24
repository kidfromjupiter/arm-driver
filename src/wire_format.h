#include <cstdint>

#pragma pack(push, 1)

typedef struct {
  uint8_t side;
  uint32_t sequence_number;
  float x;
  float y;
  float z;
  float qw;
  float qx;
  float qy;
  float qz;
  uint8_t button_pressed;
} packet_format_t;


#pragma pack(pop)
