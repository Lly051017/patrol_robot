#ifndef PULSE_MOTION_H
#define PULSE_MOTION_H
#include <stdint.h>
/* Private legacy pulse commands: ControlTask only. */
void Pulse_BindControlTask(void);
void Pulse_Move(int32_t lateral, int32_t forward, int32_t turn);
void Car_Forward(int32_t pulses);
void Car_Backward(int32_t pulses);
void Car_Left(int32_t pulses);
void Car_Right(int32_t pulses);
void Motor_Heading_AutoUpdate(void);
void Pulse_GetOutput(int32_t pwm[4]);
#endif
