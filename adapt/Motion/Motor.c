#include "Motor.h"
#include "PWM.h"
void Motor_Init(void)
{
    gpio_init(MOTOR_L1_DIR, GPO, 0, GPO_PUSH_PULL);
    gpio_init(MOTOR_L2_DIR, GPO, 0, GPO_PUSH_PULL);
    gpio_init(MOTOR_R1_DIR, GPO, 0, GPO_PUSH_PULL);
    gpio_init(MOTOR_R2_DIR, GPO, 0, GPO_PUSH_PULL);
}

/*********************************************************************************************************************
 * 函数名称: Motor_Set
 * 函数功能: 设置单个电机的转速和方向
 ********************************************************************************************************************/
static void Motor_Set(gpio_pin_enum dir_pin, pwm_channel_enum pwm_pin, int32 pwm)
{
    if (pwm > 0)
    {
        gpio_set_level(dir_pin, 1);
        pwm_set_duty(pwm_pin, (uint32)pwm);
    }
    else if (pwm < 0)
    {
        gpio_set_level(dir_pin, 0);
        pwm_set_duty(pwm_pin, (uint32)(-pwm));
    }
    else
    {
        /* pwm == 0: 仅关闭 PWM，不改变方向引脚状态 */
        pwm_set_duty(pwm_pin, 0);
    }
}

void Motor_Apply(const int32_t pwm[4])
{
    Motor_Set(MOTOR_L1_DIR, PWM_CH1_L1, pwm[0]);
    Motor_Set(MOTOR_L2_DIR, PWM_CH3_L2, pwm[1]);
    Motor_Set(MOTOR_R1_DIR, PWM_CH2_R1, pwm[2]);
    Motor_Set(MOTOR_R2_DIR, PWM_CH4_R2, pwm[3]);
}

void Motor_Stop(void)
{
    static const int32_t zero[4] = {0};
    Motor_Apply(zero);
}

/* 底盘任务使用的运行指示和故障停机接口。 */
void Board_ToggleControlIndicator(void)
{
    gpio_toggle_level(B9);
}

void Board_InhibitMotion(void)
{
    __disable_irq();
    Motor_Stop();
}
