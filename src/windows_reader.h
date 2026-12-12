#pragma once
#include <io.h>
#include <fcntl.h>

#include "reader.h"
#include <errno.h>
#include <windows.h>
#include <cstdio>


class WindowsSerialReader final : public BaseReader{
    public:
    WindowsSerialReader(vr::ETrackedControllerRole role, const char* path)
      : BaseReader(role) {
        HANDLE hSerial;
        hSerial = CreateFile("COM9",
                                GENERIC_READ ,
                                0,
                                0,
                                OPEN_EXISTING,
                                FILE_ATTRIBUTE_NORMAL,
                                0);
                                
        if (hSerial==INVALID_HANDLE_VALUE){
            if(GetLastError()==ERROR_FILE_NOT_FOUND){
            //serial port does not exist. Inform user.
                printf("serial port does not exist");
            }else{
                printf("Invalid handle value");
            }
            //some other error occurred. Inform user.
            return;
        }             


        DCB dcbSerialParams = {0};
        dcbSerialParams.DCBlength=sizeof(dcbSerialParams);

        if (!GetCommState(hSerial, &dcbSerialParams)) {
        //error getting state
            printf("Error getting state");
            CloseHandle(hSerial);
            return;
        }

        dcbSerialParams.BaudRate=CBR_115200;
        dcbSerialParams.ByteSize=8;
        dcbSerialParams.StopBits=ONESTOPBIT;
        dcbSerialParams.Parity=NOPARITY;
        dcbSerialParams.fDtrControl = DTR_CONTROL_ENABLE;

        if(!SetCommState(hSerial, &dcbSerialParams)){
        //error setting serial port state
            printf("Error setting serial port state");
            CloseHandle(hSerial);
            return;
        }

        COMMTIMEOUTS timeouts={0};
        timeouts.ReadIntervalTimeout=50;
        timeouts.ReadTotalTimeoutConstant=2000;
        timeouts.ReadTotalTimeoutMultiplier=10;


        if(!SetCommTimeouts(hSerial, &timeouts)){
        //error occureed. Inform user
            printf("Error occured in configuring timeout");
            CloseHandle(hSerial);
            return;

        }

        int f = _open_osfhandle((intptr_t)hSerial, _O_BINARY | _O_RDONLY);
        if(f == -1){
            CloseHandle(hSerial);
            return;
    
        }
        fd = _fdopen(f, "rb");
        if (!fd) {  
            _close(f);
            return;
        }
        
        setvbuf(fd, nullptr, _IONBF, 0); 


        
  }
  ~WindowsSerialReader() {
    if (fd) { 
        fclose(fd); 
        fd = nullptr; 
    }
  }
};