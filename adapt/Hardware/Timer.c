/* PIT: preserve the 50 ms encoder window and IMU integration step. */
#include "Timer.h"
#include "Encoder.h"
#include "imu_driver.h"
#include "control_config.h"

void Timer2_Init(void)
{
    pit_ms_init(PIT_CH0, ENCODER_WINDOW_MS);
    interrupt_enable(PIT_IRQn);
    interrupt_set_priority(PIT_IRQn, 2);
}

void Timer2_IRQHandler(void)
{
    Encoder_Speed_PID_Update();

    IMU660RB_Update();

}
