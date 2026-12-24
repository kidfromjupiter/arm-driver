#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <sys/socket.h>
#include <unistd.h>
#include "netinet/in.h"
#include "netinet/udp.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#pragma pack(1)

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

int main() {
  int s = socket(AF_INET, SOCK_DGRAM, 0);
  struct sockaddr_in addr; 
  memset(&addr, 0, sizeof(addr));
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_family = AF_INET;
  addr.sin_port = htons(50001);

  if (connect(s,(struct sockaddr*)&addr, sizeof(struct sockaddr_in)) == -1){
    printf("Connecting failed");
  }

  while (true) {
    packet_format_t p = {
      .side = 1,
      .sequence_number = 1000,
      .x = 0,
      .y = 0,
      .z = 0,
      .qw = 0,
      .qx = 0,
      .qy = 0,
      .qz = 0,

    };
    int count = send(s, &p, sizeof(p), 0);
    if (count == -1){
      printf("Sending failed");
    }
  }
  return 0;
}
