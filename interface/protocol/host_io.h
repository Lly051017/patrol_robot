#ifndef HOST_IO_H
#define HOST_IO_H
#include <stdint.h>

typedef enum { HOST_WIFI_OK, HOST_WIFI_AP_FAILED, HOST_WIFI_TCP_FAILED } HostWifiResult;
HostWifiResult Host_WifiConnect(void);
void Host_UartWrite(const uint8_t *data, uint16_t size);
#endif
