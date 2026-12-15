#include "Speed_PID.h"

/* Preserve the original standalone per-wheel tuning, not the cascade tuning. */
static const Speed_PID Speed_PID_L1 = {.Kp = 2.0f, .Ki = 0.2f, .Kd = 2.0f, .target_speed = 0.0f, .Pwm_Max_Out = 8000, .integral_sum = 0.0f, .integral_limit = 10000.0f, .output_dead_zone = 0.0f,
                          .actual_speed_filt = 0.0f, .actual_speed_filt_last = 0.0f, .actual_speed_filt_p2 = 0.0f, .first_cycle = 1,
                          .zero_target_count = 0, .output_decay_rate = 80.0f, .zero_target_threshold = 0.15f};
static const Speed_PID Speed_PID_R1 = {.Kp = 2.0f, .Ki = 0.2f, .Kd = 2.0f, .target_speed = 0.0f, .Pwm_Max_Out = 8000, .integral_sum = 0.0f, .integral_limit = 10000.0f,  .output_dead_zone = 0.0f,
                          .actual_speed_filt = 0.0f, .actual_speed_filt_last = 0.0f, .actual_speed_filt_p2 = 0.0f, .first_cycle = 1,
                          .zero_target_count = 0, .output_decay_rate = 80.0f, .zero_target_threshold = 0.15f};
static const Speed_PID Speed_PID_L2 = {.Kp = 2.0f, .Ki = 0.2f, .Kd = 2.0f, .target_speed = 0.0f, .Pwm_Max_Out = 8000, .integral_sum = 0.0f, .integral_limit = 10000.0f,  .output_dead_zone = 0.0f,
                          .actual_speed_filt = 0.0f, .actual_speed_filt_last = 0.0f, .actual_speed_filt_p2 = 0.0f, .first_cycle = 1,
                          .zero_target_count = 0, .output_decay_rate = 80.0f, .zero_target_threshold = 0.15f};
static const Speed_PID Speed_PID_R2 = {.Kp = 2.0f, .Ki = 0.2f, .Kd = 2.0f, .target_speed = 0.0f, .Pwm_Max_Out = 8000, .integral_sum = 0.0f, .integral_limit = 10000.0f,  .output_dead_zone = 0.0f,
                          .actual_speed_filt = 0.0f, .actual_speed_filt_last = 0.0f, .actual_speed_filt_p2 = 0.0f, .first_cycle = 1,
                          .zero_target_count = 0, .output_decay_rate = 80.0f, .zero_target_threshold = 0.15f};

void Speed_PID_ResetWheels(Speed_PID wheels[4])
{
    wheels[0] = Speed_PID_L1;
    wheels[1] = Speed_PID_L2;
    wheels[2] = Speed_PID_R1;
    wheels[3] = Speed_PID_R2;
}

/**
 * @brief  v9 重写: 速度PID单步计算 (统一信号源 + 稳态泄放)
 *
 *  v8 实测 (级联模式) 暴露三个关键问题:
 *    ① P/I 项用原始 Actual_speed,D 项用滤波后 actual_speed_filt,
 *       两者相位不一致,稳态时编码器噪声让 P 项不断累积小增量,
 *       而 D 项因滤波延迟无法及时反向抵消 → output 漂移到非0值
 *    ② 增量式PID没有"目标=0时强制衰减"机制,外环死区锁定后
 *       内环 target_speed=0 但 output 残留 (实测 ~ -317),
 *       电机持续输出小推力,引发位置爬过目标的现象
 *    ③ anti-windup 只在饱和时生效,稳态远未饱和,完全无作用
 *
 *  v9 修复策略:
 *    [A] e_raw 改用 actual_speed_filt 计算 (P/I/D 信号源统一)
 *    [B] 引入"零目标静默泄放":
 *         当 target_speed 连续多周期为零 且 实际速度也接近零 时,
 *         每周期对 output 施加固定速率衰减,直至 output 归零
 *    [C] 静默期间不累加增量 (P/I/D 全部 ΔU=0),避免噪声漂移
 *    [D] 静默期间锁住 error_last/prev2 = 0,避免下次启动产生跳变
 *
 *  数学背景:
 *    标准增量 PID:    u(k) = u(k-1) + ΔP + ΔI + ΔD
 *    v9 静默逻辑:     若 |target| < ε 且 |y_filt| < ε 持续 N 周期:
 *                       u(k) = u(k-1) - sign(u(k-1)) × R, 直至 |u| < R 后清零
 *                     R = output_decay_rate (典型 50~100 PWM/周期)
 *                     N = 由 zero_target_count 阈值控制 (典型 3 周期)
 */
void Speed_PID_Calculate(Speed_PID *pid, float current_speed)
{
    /* 更新实际速度 */
    pid->Actual_speed = current_speed;

    /* [v8] 速度反馈一阶低通滤波 */
    pid->actual_speed_filt = 0.7f * pid->actual_speed_filt
                           + 0.3f * pid->Actual_speed;

    /*
     * [v9 修复 ①] 误差用滤波后速度计算,P/I/D 三项使用同一个信号源
     *   这样稳态时编码器噪声经低通滤波被大幅衰减,e_raw 几乎为 0,
     *   ΔP/ΔI/ΔD 都不再因噪声跳动
     */
    float e_raw = pid->target_speed - pid->actual_speed_filt;

    /* [v8] 首周期保护 */
    if (pid->first_cycle) {
        pid->first_cycle             = 0;
        pid->error_last              = e_raw;
        pid->error_prev2             = e_raw;
        pid->error_current           = e_raw;
        pid->actual_speed_filt_last  = pid->actual_speed_filt;
        pid->actual_speed_filt_p2    = pid->actual_speed_filt;
        pid->zero_target_count       = 0;
        return;
    }

    /*
     * [v9 修复 ②] 零目标检测 - 静默泄放触发条件:
     *   1. target_speed 接近 0  (单环模式下用户主动给 0)
     *   2. 实际速度也接近 0     (电机已停下)
     *   3. 状态持续 N 周期      (防止瞬态误触发)
     *
     * [v11] 级联模式下,外环锁定时 PID.c 的 cascade_step 会直接绕过内环,
     *   所以内环的"软静默"机制主要服务于单环模式 (Speed_PID 直接被外部
     *   赋 target_speed=0)。v10 引入的 output_is_small 限制反而会让
     *   单环模式需要先衰减到 |output|<200 才进入静默,逻辑反复,因此移除。
     */
    float zero_th  = (pid->zero_target_threshold > 0.0f)
                   ? pid->zero_target_threshold : 0.5f;  /* [v11: 0.15→0.5恢复] */
    float decay_rate = (pid->output_decay_rate > 0.0f)
                   ? pid->output_decay_rate : 80.0f;     /* 默认 80 PWM/周期 */

    int target_is_zero = (pid->target_speed > -zero_th)
                      && (pid->target_speed <  zero_th);
    int speed_is_zero  = (pid->actual_speed_filt > -2.0f)   /* 实际速度容忍带 ±2 */
                      && (pid->actual_speed_filt <  2.0f);

    if (target_is_zero) {
        if (pid->zero_target_count < 0xFFFFu) pid->zero_target_count++;
    } else {
        pid->zero_target_count = 0;
    }

    /* === 静默泄放分支 === [v11: 移除 output_is_small 限制] */
    if (target_is_zero && speed_is_zero && pid->zero_target_count >= 3) {
        /* 不再做 PID 增量,只做线性衰减让 output 平滑归零 */
        if (pid->output >  decay_rate) {
            pid->output -= decay_rate;
        } else if (pid->output < -decay_rate) {
            pid->output += decay_rate;
        } else {
            pid->output = 0.0f;            /* 直接归零,避免在 ±decay_rate 内振荡 */
        }
        /* 锁住误差历史为 0,确保下次目标变化时从干净状态启动 */
        pid->error_last           = 0.0f;
        pid->error_prev2          = 0.0f;
        pid->error_current        = 0.0f;
        pid->actual_speed_filt_last = pid->actual_speed_filt;
        pid->actual_speed_filt_p2   = pid->actual_speed_filt;
        return;
    }

    /* === 正常 PID 增量计算分支 === */
    float dP = pid->Kp * (e_raw - pid->error_last);
    float dI = pid->Ki * e_raw;
    float dD = -pid->Kd * (pid->actual_speed_filt
                         - 2.0f * pid->actual_speed_filt_last
                         + pid->actual_speed_filt_p2);

    float increment = dP + dI + dD;
    float output    = pid->output + increment;

    /* 输出限幅 */
    int saturated = 0;
    if (output >  pid->Pwm_Max_Out) { output =  pid->Pwm_Max_Out; saturated = 1; }
    if (output < -pid->Pwm_Max_Out) { output = -pid->Pwm_Max_Out; saturated = 1; }

    /* Anti-windup */
    if (saturated && ((output > 0 && dI > 0) || (output < 0 && dI < 0))) {
        output -= dI;
        if (output >  pid->Pwm_Max_Out) output =  pid->Pwm_Max_Out;
        if (output < -pid->Pwm_Max_Out) output = -pid->Pwm_Max_Out;
    }

    /* 输出死区 */
    if (output > -pid->output_dead_zone && output < pid->output_dead_zone) {
        output = 0.0f;
    }

    /* 状态更新 */
    pid->error_prev2            = pid->error_last;
    pid->error_last             = e_raw;
    pid->error_current          = e_raw;
    pid->actual_speed_filt_p2   = pid->actual_speed_filt_last;
    pid->actual_speed_filt_last = pid->actual_speed_filt;

    pid->output = output;
}
