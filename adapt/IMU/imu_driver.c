#include "imu_driver.h"
#include "zf_common_headfile.h"
#include "control_config.h"
#include "attitude.h"

static volatile bool calibrated;

bool IMU_IsReady(void)
{
    return calibrated;
}

bool IMU_Init(void)
{
    calibrated = false;
    return imu660rb_init() == 0;
}

/**
 * @brief  在车体静止时采样 Z 轴陀螺仪，取平均值作为零偏。
 * @return 零偏（度/秒）；返回前将当前航向重新设为参考零点。
 */
float IMU_CalibrateBias(void)
{
    system_delay_ms(200);
    float offset = 0.0f;
    for (int i = 0; i < CALIB_SAMPLES; i++)
    {
        imu660rb_get_gyro();
        offset += imu660rb_gyro_transition(imu660rb_gyro_z);
        system_delay_ms(10);
    }
    offset /= CALIB_SAMPLES;
    IMU660RB_Reset_Heading();
    return offset;
}

/* 完成零偏计算并初始化航向环后，才允许 PIT 更新航向。 */
void IMU_EnableSampling(void)
{
    calibrated = true;
}

void IMU660RB_Update(void)
{
    if (!calibrated) return;
    imu660rb_get_gyro();
    Attitude_Integrate(imu660rb_gyro_transition(imu660rb_gyro_z));
}
