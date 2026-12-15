#include "imu_driver.h"
#include "zf_common_headfile.h"
#include "control_config.h"
#include "IMU660RB.h"
#include "logger.h"

static volatile bool calibrated;
bool IMU_IsReady(void) { return calibrated; }

void Init_IMU660RB(void)
{
    calibrated = false;
    if (imu660rb_init()) {
#if LOG_ENABLED && LOG_IMU_ENABLE
        Logger_BootRecord(LOG_LEVEL_ERROR, "IMU", "Initialization failed", 0);
#endif
        return;
    }
#if LOG_AT(LOG_LEVEL_INFO) && LOG_IMU_ENABLE
    Logger_BootRecord(LOG_LEVEL_INFO, "IMU", "Initialized", 0);
#endif
    system_delay_ms(200);
    float offset = 0.0f;
    for (int i = 0; i < CALIB_SAMPLES; i++) {
        imu660rb_get_gyro();
        offset += imu660rb_gyro_transition(imu660rb_gyro_z);
        system_delay_ms(10);
    }
    offset /= CALIB_SAMPLES;
    IMU660RB_Reset_Heading();
    Heading_Init(offset);
    calibrated = true;
#if LOG_AT(LOG_LEVEL_INFO) && LOG_IMU_ENABLE
    Logger_BootRecord(LOG_LEVEL_INFO, "IMU", "Calibration completed offset_dps=%.4f", offset);
#endif
}

void IMU660RB_Update(void)
{
    if (!calibrated) return;
    imu660rb_get_gyro();
    Attitude_Integrate(imu660rb_gyro_transition(imu660rb_gyro_z));
}
