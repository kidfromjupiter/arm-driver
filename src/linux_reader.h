#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cstdio>

#include "reader.h"

class LinuxSerialReader final : public BaseReader {
 public:
  LinuxSerialReader(const char* path) : BaseReader() {
    struct termios settings;
    fd = fopen("/dev/pts/4", "rb");

    if (!fd || tcgetattr(fileno(fd), &settings)) {
      perror("Couldn't open port");
      return;
    }

    cfmakeraw(&settings);
    cfsetibaud(&settings, B115200);

    if (tcsetattr(fileno(fd), TCSANOW, &settings) == -1) {
      perror("Couldn't set baud rate settings");
      return;
    }
  }
  ~LinuxSerialReader() { fclose(fd); }
};

inline std::unique_ptr<BaseReader> BaseReader::create(const char* path) {
  return std::make_unique<LinuxSerialReader>(path);
}
