#ifndef WHEEL_SAMPLE_H
#define WHEEL_SAMPLE_H
#include <stdint.h>
/* 车轮固定顺序：左前、左后、右前、右后。 */
enum { WHEEL_L1, WHEEL_L2, WHEEL_R1, WHEEL_R2, WHEEL_COUNT };
typedef struct {
    uint32_t total[WHEEL_COUNT]; /* 按 2^32 自然回绕，任务不清零 */
    int16_t delta[WHEEL_COUNT]; /* 每 50 ms 的有符号脉冲数 */
} WheelSample;
#endif
