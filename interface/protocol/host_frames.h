#ifndef HOST_FRAMES_H
#define HOST_FRAMES_H
#include <stdint.h>

#define WIFI_FLOAT_MAX_COUNT 10

typedef struct
{
    float data[WIFI_FLOAT_MAX_COUNT];
    uint8_t count, valid;
} wifi_frame_t;

/* 原有可选帧处理函数，不定义控制协议，也不会自动解析。 */
extern wifi_frame_t wifi_rx_frame;
extern float uart4_parameter[64];
uint8_t wifi_parse_frame(const char *text, wifi_frame_t *frame);
uint32_t wifi_receive(void);
uint8_t wifi_send_floats(const float *values, uint8_t count);
void uart4_printf(const char *fmt, ...);
void uart4_parameter_analysis(uint16_t maxCount);
#endif
