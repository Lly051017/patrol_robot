#ifndef MECANUM_KINEMATICS_H
#define MECANUM_KINEMATICS_H
#include "chassis_config.h"

typedef struct {
    float k_mm;          /* （轴距 + 轮距）/ 2 */
    float pulses_per_mm;
    float max_wheel_mm_s;
} MecanumModel;

bool Mecanum_BuildModel(const MecanumCalibration *cal, MecanumModel *out);
bool Mecanum_InverseKinematics(float k_mm, MecanumTwist twist, MecanumWheels *out);
bool Mecanum_ForwardKinematics(float k_mm, MecanumWheels wheels, MecanumTwist *out);
bool Mecanum_NormalizeWheelSpeed(float limit, MecanumWheels *wheels);
MecanumTwist Mecanum_Vector(float speed, float direction_deg);
float Mecanum_WrapDegrees(float angle);
void Mecanum_PulseTargets(int32_t forward, int32_t left, int32_t turn, int32_t target[4]);
#endif
