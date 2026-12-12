#include <errno.h>
#include <fcntl.h>
#include <unistd.h>

#include "reader.h"

class LinuxSerialReader final : public BaseReader {
 public:
  LinuxSerialReader(vr::ETrackedControllerRole role, const char* path)
      : BaseReader(role) {
    FILE* fd = fopen("/dev/pts/4", "rb");
    if (!fd) {
      printf("Couldn't open port");
    }
  }
  ~LinuxSerialReader() {}

 private:
  FILE fd;
};

