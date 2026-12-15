#include "mecanum_kinematics.h"
#include <math.h>
#include <stddef.h>

#define PI_F 3.14159265358979323846f

static bool positive(float v) { return isfinite(v) && v > 0.0f; }

bool Mecanum_BuildModel(const MecanumCalibration *cal, MecanumModel *out)
{
    if (!cal || !out || !cal->verified || !positive(cal->wheelbase_mm) ||
        !positive(cal->track_mm) || !positive(cal->max_wheel_mm_s)) return false;
    float k = (cal->wheelbase_mm + cal->track_mm) * 0.5f;
    float ppm = cal->pulses_per_mm;
    if (ppm == 0.0f) {
        if (!positive(cal->diameter_mm) || !positive(cal->pulses_per_wheel_rev)) return false;
        ppm = cal->pulses_per_wheel_rev / (PI_F * cal->diameter_mm);
    }
    if (!positive(k) || !positive(ppm) || !positive(ppm * cal->max_wheel_mm_s)) return false;
    *out = (MecanumModel){k, ppm, cal->max_wheel_mm_s};
    return true;
}

bool Mecanum_InverseKinematics(float k, MecanumTwist t, MecanumWheels *out)
{
    if (!out || !positive(k)) return false;
    float turn = k * t.wz;
    MecanumWheels result = {{t.vx - t.vy - turn, t.vx + t.vy - turn,
                            t.vx + t.vy + turn, t.vx - t.vy + turn}};
    for (int i = 0; i < 4; ++i) if (!isfinite(result.v[i])) return false;
    *out = result;
    return true;
}

bool Mecanum_ForwardKinematics(float k, MecanumWheels wheels, MecanumTwist *out)
{
    if (!out || !positive(k)) return false;
    const float *v = wheels.v;
    MecanumTwist result = {
        ( v[0] + v[1] + v[2] + v[3]) * 0.25f,
        (-v[0] + v[1] + v[2] - v[3]) * 0.25f,
        (-v[0] - v[1] + v[2] + v[3]) * 0.25f / k
    };
    if (!isfinite(result.vx) || !isfinite(result.vy) || !isfinite(result.wz)) return false;
    *out = result;
    return true;
}

bool Mecanum_NormalizeWheelSpeed(float limit, MecanumWheels *wheels)
{
    if (!wheels || !positive(limit)) return false;
    float peak = 0;
    for (int i = 0; i < 4; ++i) {
        float mag = fabsf(wheels->v[i]);
        if (!isfinite(mag)) return false;
        if (mag > peak) peak = mag;
    }
    if (peak > limit) {
        const float scale = limit / peak;
        for (int i = 0; i < 4; ++i) wheels->v[i] *= scale;
    }
    return true;
}

float Mecanum_WrapDegrees(float angle)
{
    float a = fmodf(angle, 360.0f);
    if (a > 180.0f) a -= 360.0f;
    if (a < -180.0f) a += 360.0f;
    return a;
}

MecanumTwist Mecanum_Vector(float speed, float direction_deg)
{
    float rad = Mecanum_WrapDegrees(direction_deg) * (PI_F / 180.0f);
    return (MecanumTwist){speed * cosf(rad), speed * sinf(rad), 0.0f};
}
