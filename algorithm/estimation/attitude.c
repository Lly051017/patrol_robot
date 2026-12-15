#include "attitude.h"
#include "control_config.h"

/* One writer (PIT); aligned 32-bit read on Cortex-M7. Keep the original
 * integration, including the absence of bias subtraction. */
static volatile float g_heading;
void Attitude_Integrate(float gyro_z)
{
    g_heading += gyro_z * GYRO_DT;

    /* 航向角归入 [0°, 360°), 保持角度范围一致性 */
    if (g_heading >= 360.0f)
    {
        g_heading -= 360.0f;
    }
    if (g_heading < 0.0f)
    {
        g_heading += 360.0f;
    }
}

float IMU660RB_Get_Heading(void)
{
    return g_heading;
}

/**
 * @brief  重置航向角为 0°
 *
 * 将内部航向 g_heading 设为 0, 零偏和PID参数不受影响。
 * 常用于在已知方向上建立新参考系。
 */
void IMU660RB_Reset_Heading(void)
{
    g_heading = 0.0f;
}
