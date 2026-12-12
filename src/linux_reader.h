#include <errno.h>
#include <fcntl.h>
#include <unistd.h>

#include <cstdio>

#include "reader.h"

class LinuxSerialReader final : public BaseReader {
 public:
  LinuxSerialReader(const char* path) : BaseReader() {
    fd = fopen("/dev/pts/4", "rb");
    if (!fd) {
      printf("Couldn't open port");
    }
  }
  ~LinuxSerialReader() { fclose(fd); }
};

inline std::unique_ptr<BaseReader> BaseReader::create(const char* path) {
  return std::make_unique<LinuxSerialReader>(path);
}
