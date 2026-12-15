#ifndef MECANUM_KINEMATICS_H
#define MECANUM_KINEMATICS_H
#include <stdbool.h>

/* Robot frame: +x forward, +y left, +wz CCW. Linear units mm/s. */
typedef struct { float vx, vy, wz; } MecanumTwist;
typedef struct { float v[4]; } MecanumWheels; /* L1 L2 R1 R2 */
typedef struct {
    float wheelbase_mm, track_mm;
    float pulses_per_mm;  /* 0: derive from diameter and effective wheel counts */
    float diameter_mm, pulses_per_wheel_rev;
    float max_wheel_mm_s;
    bool verified;
} MecanumCalibration;

typedef struct {
    float k_mm;          /* (wheelbase + track) / 2 */
    float pulses_per_mm;
    float max_wheel_mm_s;
} MecanumModel;

bool Mecanum_BuildModel(const MecanumCalibration *cal, MecanumModel *out);
bool Mecanum_InverseKinematics(float k_mm, MecanumTwist twist, MecanumWheels *out);
bool Mecanum_ForwardKinematics(float k_mm, MecanumWheels wheels, MecanumTwist *out);
bool Mecanum_NormalizeWheelSpeed(float limit, MecanumWheels *wheels);
MecanumTwist Mecanum_Vector(float speed, float direction_deg);
float Mecanum_WrapDegrees(float angle);
#endif
