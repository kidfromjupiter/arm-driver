#include "linux_reader.h"
#include <memory>

LinuxReader::LinuxReader(const char* path) : BaseReader() {
    fd = socket(AF_INET, SOCK_DGRAM, 0);  
    struct sockaddr_in addr; 
    memset(&addr, 0, sizeof(addr));
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_family = AF_INET;
    addr.sin_port = htons(50000);

    if (bind(fd,(struct sockaddr*)&addr, sizeof(struct sockaddr_in)) == -1){
        
       printf("Binding failed"); 
    };
  }
std::unique_ptr<BaseReader> BaseReader::create(const char* path) {
  return std::make_unique<LinuxReader>(path);
}
