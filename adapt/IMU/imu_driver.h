#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H
#include <stdbool.h>
void Init_IMU660RB(void);
void IMU660RB_Update(void);
bool IMU_IsReady(void);
#endif
