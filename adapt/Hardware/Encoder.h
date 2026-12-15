#ifndef ENCODER_H
#define ENCODER_H
#include "wheel_sample.h"
void Encoder_Init(void);
void Encoder_Speed_PID_Update(void);
WheelSample Encoder_Snapshot(void);
#endif
