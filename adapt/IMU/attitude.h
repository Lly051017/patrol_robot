#ifndef ATTITUDE_H
#define ATTITUDE_H
void Attitude_Integrate(float gyro_z);
float IMU660RB_Get_Heading(void);
void IMU660RB_Reset_Heading(void);
#endif
