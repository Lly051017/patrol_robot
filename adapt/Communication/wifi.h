#ifndef WIFI_DRIVER_H
#define WIFI_DRIVER_H
#include <stdint.h>

/* 驱动层仅负责原始数据传输，不解析上位机数据帧。 */
enum { WIFI_INIT_OK, WIFI_INIT_AP_FAILED, WIFI_INIT_TCP_FAILED };
uint8_t WifiDriver_Connect(void);
uint32_t WifiDriver_Read(uint8_t *buffer, uint32_t capacity);
uint8_t WifiDriver_SendText(const char *text);
#endif
