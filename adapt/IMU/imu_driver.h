#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H
#include <stdbool.h>
bool IMU_Init(void);
float IMU_CalibrateBias(void);
void IMU_EnableSampling(void);
void IMU660RB_Update(void);
bool IMU_IsReady(void);
#endif
