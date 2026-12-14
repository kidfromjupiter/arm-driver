#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cstdio>

#include "reader.h"

class LinuxReader final : public BaseReader {
 public:
  LinuxReader(const char* path) : BaseReader() {
    struct termios settings;
    fd = fopen("/dev/ttyACM0", "rb");

    if (!fd || tcgetattr(fileno(fd), &settings)) {
      perror("Couldn't open port");
      return;
    }

    cfmakeraw(&settings);
    // Set the input and output baud rates to 115200 in the  port settings.
    cfsetispeed(&settings, B115200);
    cfsetospeed(&settings, B115200);

    if (tcsetattr(fileno(fd), TCSANOW, &settings) == -1) {
      perror("Couldn't set baud rate settings");
      return;
    }
  }
  ~LinuxReader() { fclose(fd); }
};

inline std::unique_ptr<BaseReader> BaseReader::create(const char* path) {
  return std::make_unique<LinuxReader>(path);
}
