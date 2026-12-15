#ifndef IMU660RB_H
#define IMU660RB_H
#include <stdint.h>
#include "attitude.h"

/* Internal heading controller. Legacy yaw is positive clockwise in degrees. */
void Heading_Init(float offset);
void Heading_Lock(void);
void Heading_Unlock(void);
uint8_t Heading_Is_Locked(void);
void Heading_Suppress(uint8_t on);
void Heading_Update(void);
float IMU660RB_Get_Yaw_Offset(void);
void Heading_Rotate(float angle_deg);
uint8_t IMU660RB_Is_Rotating(void);
#endif
