#include <errno.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#include "netinet/in.h"
#include "netinet/udp.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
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

  if (bind(s,(struct sockaddr*)&addr, sizeof(struct sockaddr_in)) == -1){
     printf("Binding failed"); 
  };


  while (true) {
    packet_format_t p;
    int count = recv(s, &p, sizeof(p), 0);
    if (count == -1){
      printf("receiving failed");
    }
    printf("%d\n", p.sequence_number);
  }
  return 0;
}
