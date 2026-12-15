#ifndef WHEEL_SAMPLE_H
#define WHEEL_SAMPLE_H
#include <stdint.h>
/* Physical order: front left, rear left, front right, rear right. */
enum { WHEEL_L1, WHEEL_L2, WHEEL_R1, WHEEL_R2, WHEEL_COUNT };
typedef struct {
    uint32_t total[WHEEL_COUNT]; /* modulo 2^32, never reset from the task */
    int16_t delta[WHEEL_COUNT]; /* signed pulses per 50 ms */
} WheelSample;
#endif
