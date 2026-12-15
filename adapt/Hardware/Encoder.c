#include "Encoder.h"
#include "zf_common_headfile.h"

static volatile WheelSample sample;

void Encoder_Init(void)
{
    encoder_quad_init(QTIMER1_ENCODER1, QTIMER1_ENCODER1_CH1_C0, QTIMER1_ENCODER1_CH2_C1);
    encoder_quad_init(QTIMER1_ENCODER2, QTIMER1_ENCODER2_CH1_C2, QTIMER1_ENCODER2_CH2_C24);
    encoder_quad_init(QTIMER2_ENCODER1, QTIMER2_ENCODER1_CH1_C3, QTIMER2_ENCODER1_CH2_C4);
    encoder_quad_init(QTIMER2_ENCODER2, QTIMER2_ENCODER2_CH1_C5, QTIMER2_ENCODER2_CH2_C25);
}

/**
 * @brief 编码器更新函数
 * @details 在周期中断函数中定期调用此函数来更新编码器计数值，防止硬件计数器溢出
 * @return void
 */
void Encoder_Speed_PID_Update(void)
{
    sample.delta[WHEEL_L1] = encoder_get_count(QTIMER1_ENCODER2);
    sample.total[WHEEL_L1] += sample.delta[WHEEL_L1];
    encoder_clear_count(QTIMER1_ENCODER2);

    sample.delta[WHEEL_L2] = encoder_get_count(QTIMER2_ENCODER1);
    sample.total[WHEEL_L2] += sample.delta[WHEEL_L2];
    encoder_clear_count(QTIMER2_ENCODER1);

    sample.delta[WHEEL_R1] = -encoder_get_count(QTIMER1_ENCODER1);
    sample.total[WHEEL_R1] += sample.delta[WHEEL_R1];
    encoder_clear_count(QTIMER1_ENCODER1);

    sample.delta[WHEEL_R2] = -encoder_get_count(QTIMER2_ENCODER2);
    sample.total[WHEEL_R2] += sample.delta[WHEEL_R2];
    encoder_clear_count(QTIMER2_ENCODER2);
}

WheelSample Encoder_Snapshot(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    WheelSample copy = sample;
    __set_PRIMASK(mask);
    return copy;
}
