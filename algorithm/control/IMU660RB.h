#ifndef IMU660RB_H
#define IMU660RB_H
#include <stdint.h>

/* 内部航向控制器：沿用原航向角定义，顺时针为正，单位为度。 */
void Heading_Init(float offset);
void Heading_Lock(void);
void Heading_Unlock(void);
uint8_t Heading_Is_Locked(void);
void Heading_Suppress(uint8_t on);
void Heading_Update(float errorHeading, float measuredHeading);
float IMU660RB_Get_Yaw_Offset(void);
void Heading_Rotate(float angleDeg, float heading);
uint8_t IMU660RB_Is_Rotating(void);
#endif
