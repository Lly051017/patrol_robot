#include "IMU660RB.h"
#include "control_config.h"
#include "PID.h"
#include <math.h>

typedef struct {
    float Kp;                  /**< 比例增益: 航向误差(°) → omega(PWM)的映射系数       */
    float Ki;                  /**< 积分增益: 消除稳态航向静差                         */
    float Kd;                  /**< 微分增益: 抑制修正过冲                             */
    float integral;            /**< 积分累加器(带反算抗饱和), 每个控制周期累加航向误差   */
    float error_last;          /**< 上一周期航向误差(°)                                */
    float measurement_last;    /**< 上一周期测量值(航向角°), 用于微分对测量值抑制kick   */
    float d_filtered;          /**< 微分一阶低通滤波输出                               */
    float d_filtered2;         /**< 微分二阶低通滤波输出, 两级串联更强高频抑制         */
    float output_last;         /**< 上一周期输出, 用于输出变化率限制与抗饱和计算        */
    float output_max;          /**< omega 最大输出限幅(PWM)                            */
    float integral_limit;      /**< 积分项累积上限(°·s)                                */
} Heading_PID;

static float g_gyro_z_offset = 0.0f;
static Heading_PID g_heading_pid;
static float g_omega_pwm = 0.0f;
static uint8_t g_heading_locked = 0;
static float g_ref_heading = 0.0f;
static uint8_t  g_rotating = 0;
static float  g_rotate_target = 0.0f;
static uint16_t g_rotate_done_cnt = 0;
static uint8_t  g_yaw_hold = 0;

/* =====================================================================
 *  内部函数
 * ===================================================================== */

/*
 * @brief  复位航向 PID 内部状态
 * 清零积分累加器和上一周期误差
 * 在 Heading_Lock 时调用, 防止旧航向锁定的 PID 累积状态
 * (如积分项)影响新航向锁定的启动瞬态
 */
static void heading_pid_reset(void)
{
    /* 积分项清零: 避免旧运动的积分残留导致新运动启动时输出偏置 */
    g_heading_pid.integral = 0.0f;
    /* 误差与测量值历史清零: 使微分项首次计算时为 0, 避免启动瞬间微分跳变 */
    g_heading_pid.error_last = 0.0f;
    g_heading_pid.measurement_last = 0.0f;
    /* 微分滤波双级清零: 避免旧噪声残留 */
    g_heading_pid.d_filtered = 0.0f;
    g_heading_pid.d_filtered2 = 0.0f;
    /* 输出历史清零 */
    g_heading_pid.output_last = 0.0f;
}

static float heading_pid_calculate(float error, float measurement)
{
    /* --- 航向误差归入 ±180° ---
     * 陀螺航向为 [0°,360°), 两个角度相减可能产生 -359° ~ +359° 的范围。
     * 归入 ±180° 后, 340° → -20°, 修正方向正确。           */
    if (error > 180.0f)  error -= 360.0f;
    if (error < -180.0f) error += 360.0f;

    float abs_err = (error > 0.0f) ? error : -error;

    /* --- 死区处理 (稳态防抖 + 渐变衰减 + 硬归零) ---
     * 误差在死区内: 冻结积分累积, 微分清零, 输出渐变衰减到0
     * 0.1衰减系数: 比0.2更快归零, 消除死区边缘来回修正的残余振荡
     * 硬归零: |output|<5 时直接置0, 彻底停掉电机微振 */
    if (abs_err < HEADING_DEADBAND) {
        g_heading_pid.error_last = error;
        g_heading_pid.measurement_last = measurement;
        g_heading_pid.d_filtered = 0.0f;
        g_heading_pid.d_filtered2 = 0.0f;
        /* 输出渐变衰减(每周期×0.1), 更快归零 */
        float output_decay = g_heading_pid.output_last * 0.1f;
        /* 硬归零: 输出已很小时直接置0, 消除残余微振 */
        if (output_decay > -5.0f && output_decay < 5.0f) {
            output_decay = 0.0f;
        }
        g_heading_pid.output_last = output_decay;
        return output_decay;
    }

    /* --- 连续变增益 (Continuous Gain Scheduling) ---
     * 用误差大小连续插值 Kp 和 Kd, 彻底消除硬切换跳变。
     * blend=0: 完全平稳区 (|error| ≤ ENTER)
     * blend=1: 完全快速区 (|error| ≥ EXIT)
     * 中间: 线性过渡, Kp/Kd 连续变化无跳变                */
    float blend;
    if (abs_err <= HEADING_SETTLE_ENTER) {
        blend = 0.0f;
    } else if (abs_err >= HEADING_SETTLE_EXIT) {
        blend = 1.0f;
    } else {
        blend = (abs_err - HEADING_SETTLE_ENTER) /
                (HEADING_SETTLE_EXIT - HEADING_SETTLE_ENTER);
    }

    float kp_eff = HEADING_KP_SLOW + blend * (HEADING_KP_FAST - HEADING_KP_SLOW);
    float kd_eff = HEADING_KD_SLOW + blend * (HEADING_KD_FAST - HEADING_KD_SLOW);
    float ki_eff = HEADING_KI;  /* 积分增益全程一致 */

    /* --- P: 比例项 --- */
    float p = kp_eff * error;

    /* --- D: 微分项 (对测量值微分 + 一阶低通滤波) ---
     * 1. 对测量值微分 (Derivative on Measurement):
     *    raw_d = -Kd × (measurement - measurement_last)
     *    避免设定值突变引起微分 kick
     * 2. 单级一阶低通滤波: 系数取 HEADING_D_FILTER_ALPHA
     *    原二阶串联时间常数≈16ms > 振荡周期, D项相位严重滞后反而加剧振荡
     *    改为单级: 相位滞后减半, D项可有效参与阻尼 */
    float measurement_delta = measurement - g_heading_pid.measurement_last;
    float raw_d = -kd_eff * measurement_delta;

    /* 单级低通滤波 */
    g_heading_pid.d_filtered = HEADING_D_FILTER_ALPHA * raw_d +
                               (1.0f - HEADING_D_FILTER_ALPHA) * g_heading_pid.d_filtered;
    float d = g_heading_pid.d_filtered;

    g_heading_pid.error_last = error;
    g_heading_pid.measurement_last = measurement;

    /* --- I: 积分项 (积分分离 + 变速累积 + 反算抗饱和) ---
     * 积分分离: |error| > HEADING_INTEGRAL_SEP 时完全冻结积分。
     *   这是消除大误差阶段超调的最关键措施:
     *   大误差时只有P+D工作, 响应快且无积分惯性冲过头。
     *   小误差(|error|<3°)时积分恢复, 逐步消除静差。
     * 变速积分:
     *   快速区(blend=1): accel=1, 自然累积
     *   平稳区(blend=0): accel=1.3, 适度加速消静差
     * 反算抗饱和: 输出饱和时将超调量反馈到积分项, 抑制 windup */
    float i = 0.0f;
    /* 变速系数: 在积分分离判断前计算, 供正向积分和反算抗饱和共用 */
    float accel = 1.0f + 0.3f * (1.0f - blend);
    if (abs_err < HEADING_INTEGRAL_SEP) {
        g_heading_pid.integral += error * HEADING_DT * accel;
        if (g_heading_pid.integral >  g_heading_pid.integral_limit)
            g_heading_pid.integral =  g_heading_pid.integral_limit;
        if (g_heading_pid.integral < -g_heading_pid.integral_limit)
            g_heading_pid.integral = -g_heading_pid.integral_limit;
        i = ki_eff * g_heading_pid.integral;
    }
    /* else: |error| >= HEADING_INTEGRAL_SEP, 积分完全冻结, i=0 */

    /* --- 合成输出 --- */
    float output = p + i + d;

    /* --- 输出限幅 --- */
    float saturated_output;
    if (output > g_heading_pid.output_max) {
        saturated_output = g_heading_pid.output_max;
    } else if (output < -g_heading_pid.output_max) {
        saturated_output = -g_heading_pid.output_max;
    } else {
        saturated_output = output;
    }

    /* --- 反算抗饱和: 饱和时将超调量反馈到积分项 ---
     * 使用与正向积分相同的变速系数, 保持算法一致性      */
    if (saturated_output != output) {
        g_heading_pid.integral += HEADING_KB * (saturated_output - output) * HEADING_DT * accel;
        if (g_heading_pid.integral >  g_heading_pid.integral_limit)
            g_heading_pid.integral =  g_heading_pid.integral_limit;
        if (g_heading_pid.integral < -g_heading_pid.integral_limit)
            g_heading_pid.integral = -g_heading_pid.integral_limit;
        /* 重新计算积分项并合成输出 */
        i = ki_eff * g_heading_pid.integral;
        output = p + i + d;
        if (output > g_heading_pid.output_max) output = g_heading_pid.output_max;
        if (output < -g_heading_pid.output_max) output = -g_heading_pid.output_max;
    }

    /* --- 输出变化率限制 (Output Rate Limiting) ---
     * 限制每周期输出最大变化量, 抑制控制信号高频抖动
     * 避免电机/机械系统因PWM突变产生振荡和磨损        */
    float output_delta = output - g_heading_pid.output_last;
    if (output_delta > HEADING_OUTPUT_RATE_MAX) {
        output = g_heading_pid.output_last + HEADING_OUTPUT_RATE_MAX;
    } else if (output_delta < -HEADING_OUTPUT_RATE_MAX) {
        output = g_heading_pid.output_last - HEADING_OUTPUT_RATE_MAX;
    }

    g_heading_pid.output_last = output;
    return output;
}

void Heading_Init(float offset)
{
    g_gyro_z_offset = offset;
    g_heading_pid.Kp = HEADING_KP_FAST;
    g_heading_pid.Ki = HEADING_KI;
    g_heading_pid.Kd = HEADING_KD_FAST;
    g_heading_pid.output_max = HEADING_OUTPUT_MAX;
    g_heading_pid.integral_limit = HEADING_INTEGRAL_LIMIT;
    heading_pid_reset();

    /* ⑥ 航向锁定状态初始化为未锁定 */
    g_heading_locked = 0;
    g_omega_pwm = 0.0f;
}

void Heading_Lock(void)
{
    g_ref_heading = g_gyro_z_offset;//不修改
    heading_pid_reset();
    g_heading_locked = 1;
}

void Heading_Unlock(void)
{
    g_heading_locked = 0;
    g_omega_pwm = 0.0f;
    g_rotating = 0;           /* 解除锁定同时取消任何进行中的旋转 */
    g_rotate_done_cnt = 0;
    g_yaw_hold = 0;           /* 兜底清除航向修正抑制, 防止残留影响后续普通模式 */
}

uint8_t Heading_Is_Locked(void)
{
    return g_heading_locked;
}

void Heading_Suppress(uint8_t on)
{
    g_yaw_hold = (on != 0) ? 1u : 0u;
}

void Heading_Rotate(float angle_deg)
{
    /* 目标航向 = 当前航向 + 旋转角, 归入 [0°,360°) */
    g_rotate_target = IMU660RB_Get_Heading() + angle_deg;
    while (g_rotate_target >= 360.0f) g_rotate_target -= 360.0f;
    while (g_rotate_target <  0.0f)   g_rotate_target += 360.0f;

    g_rotate_done_cnt = 0;
    g_rotating = 1;
    g_heading_locked = 1;        /* 旋转复用航向PID, 必须使能锁定 */
    heading_pid_reset();         /* 清积分/微分历史, 旋转从干净状态启动, omega 由0渐增 */

    /* 解除位置环死区锁定:
     * 小车到位后位置环 db_active=1, Pulse_GetOutput 会因锁定强制
     * 内环输出与电机PWM归零, 阻断旋转差速。旋转期间不再调用
     * Fuzzy_PID_Calculate, 故 Force_Unlock 后 db_active 保持 0,
     * 旋转差速可正常驱动电机。*/
    Fuzzy_PID_Force_Unlock(0xFF);
}

uint8_t IMU660RB_Is_Rotating(void)
{
    return g_rotating;
}

void Heading_Update(void)
{
    if (g_heading_locked)
    {
        /* ── 到位停稳抑制: 四轮已贴近段目标时冻结航向修正 ──
         * omega 清零 + PID 历史复位, 让位置环安静收敛进停稳容差;
         * 解除后 omega 由 0 渐增(同 Heading_Rotate 先例), 平滑恢复。
         * IMU660RB_Get_Heading() 积分在 Timer2 中断持续进行, 偏差不丢失。
         * !g_rotating: 原地旋转必须靠 omega 差速, 抑制绝不生效。 */
        if (g_yaw_hold && !g_rotating)
        {
            g_omega_pwm = 0.0f;
            heading_pid_reset();
            return;
        }

        /* 误差参考航向:
         *   旋转模式(g_rotating=1) — 以旋转目标航向 g_rotate_target 为基准,
         *                            航向PID自动驱动左右轮差速完成旋转。
         *   普通模式             — 以锁定参考航向 g_ref_heading 为基准, 保持朝向。*/
        float reference = g_rotating ? g_rotate_target : g_ref_heading;

        /* 航向误差 = 当前航向 - 参考航向, 并归入 [-180°, +180°]
         * 处理 0°/360° 边界跨越:
         *   例: ref=320°, current=350° → error=30° (右转30°即可对齐)
         *   例: ref=10°,  current=350° → error=340° → 归入 -20° (左转20°)
         *   例: ref=350°, current=10°  → error=-340° → 归入 +20° (右转20°) */
        float heading_error = IMU660RB_Get_Heading() - reference;
        if (heading_error > 180.0f)  heading_error -= 360.0f;
        if (heading_error < -180.0f) heading_error += 360.0f;

        g_omega_pwm = heading_pid_calculate(heading_error, IMU660RB_Get_Heading());

        /* ── 旋转到位判定与收尾 ───────────────────────────────────────
         * 旋转期间位置环被旁路(见 PID.c cascade_step 旋转分支), 编码器
         * 持续累积变化但不进入位置环。当航向误差进入死区并连续稳定
         * ROTATE_DONE_CYCLES 个周期, 判定旋转完成, 执行收尾:
         *   ① 清旋转标志, 恢复普通航向锁定(保持新朝向)
         *   ② 参考航向更新为旋转目标 → 之后以旋转后的新朝向保持
         *   ③ 重新基准化位置环: Cascade_PID_Clear_Position 清零编码器累计
         *      与位置目标, 使位置环以"旋转后的当前位姿"为新零点,
         *      ★ 这是消除旋转引起编码器变化干扰位置环的关键 ★ —
         *      否则解除旋转旁路后, 位置环会发现编码器偏离旧目标而反向
         *      驱动, 把刚转好的角度又"纠"回去。
         *   ④ 复位航向PID历史, 平滑切回保持模式。*/
        if (g_rotating)
        {
            float abs_err = (heading_error > 0.0f) ? heading_error : -heading_error;
            if (abs_err < ROTATE_DONE_DEADBAND)
            {
                g_rotate_done_cnt++;
                if (g_rotate_done_cnt >= ROTATE_DONE_CYCLES)
                {
                    g_rotating = 0;
                    g_rotate_done_cnt = 0;
                    g_ref_heading = g_rotate_target;   /* 新朝向作为保持基准 */
                    Cascade_PID_Clear_Position(0xFF);  /* 位置环重新基准化(关键) */
                    heading_pid_reset();               /* 清PID历史, 平滑切回保持 */
                }
            }
            else
            {
                g_rotate_done_cnt = 0;  /* 误差离开死区, 重新计数 */
            }
        }
    }
    else {
        g_omega_pwm = 0.0f;
    }
}

float IMU660RB_Get_Yaw_Offset(void)
{
    if (!g_heading_locked) return 0.0f;
    return g_omega_pwm * YAW_SPEED_SCALE;
}
