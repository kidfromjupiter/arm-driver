#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include "netinet/in.h"
#include <cstdio>
#include <sys/socket.h>

#include "reader.h"
#include <string.h>

class LinuxReader final : public BaseReader {
 public:
  LinuxReader(const char* path);
  ~LinuxReader() { close(fd); }
};

