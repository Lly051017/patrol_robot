#include "Fuzzy_Pid.h"
#include <math.h>

/* Per-command origin: resetting position must never race the PIT accumulator. */
static uint32_t total[4], origin[4];
void Fuzzy_PID_Sample(const uint32_t position[4])
{
    for (unsigned i=0; i<4; ++i) total[i] = position[i];
}
int32_t Get_Motor_Position(uint8_t id)
{
    return id < 4 ? (int32_t)(total[id] - origin[id]) : 0;
}


/* =====================================================================
 *  模糊规则表
 *
 *  行索引 = e  量化等级: 0=NB  1=NM  2=NS  3=ZO  4=PS  5=PM  6=PB
 *  列索引 = ec 量化等级: 0=NB  1=NM  2=NS  3=ZO  4=PS  5=PM  6=PB
 *  表值范围 [0, 6]，经线性反模糊化映射到对应参数区间
 * ===================================================================== */

/*
 * Kp 规则表
 *
 * 设计原则:
 *   1. e 与 ec 同号 (系统正在远离目标):
 *      → 取最大 Kp (值=6)，以最大驱动力拉回
 *      → 例: e=NB(大负误差) 且 ec=NB(误差继续变负) → Kp_Rule[0][0] = 6
 *
 *   2. e 与 ec 反号 (系统正在趋近目标):
 *      → 降低 Kp (值=2~3)，减小超调风险
 *      → 例: e=PB(大正误差) 且 ec=NB(快速逼近) → Kp_Rule[6][0] = 2
 *
 *   3. e ≈ ZO (已在目标附近):
 *      → 最小 Kp (值=0~1)，配合 KP_MIN=0.05 让接近目标时 P 项基本归零
 *      → [v2修正] 旧版 ZO 行边沿仍取 2,导致 Kp≈2.0 在小误差段持续饱和
 *      → 新版 e=ZO 且 ec=ZO → Kp_Rule[3][3] = 0,真正的"到位即松油门"
 *
 * 参数映射: level=0 → Kp=0.05, level=6 → Kp=5.0  [v2: KP_MIN由0.5降至0.05]
 *
 *        ec:  NB  NM  NS  ZO  PS  PM  PB
 */
static const uint8_t Kp_Rule[FUZZY_SET_SIZE][FUZZY_SET_SIZE] = {
    /* e=NB */ { 6,  6,  5,  5,  4,  3,  2 },
    /* e=NM */ { 5,  5,  5,  4,  3,  3,  2 },
    /* e=NS */ { 4,  4,  3,  3,  2,  2,  1 },
    /* e=ZO */ { 1,  1,  0,  0,  0,  1,  1 },   /* [v2修正] 原 {2,2,2,1,2,2,2} */
    /* e=PS */ { 1,  2,  2,  3,  3,  4,  4 },
    /* e=PM */ { 2,  3,  3,  4,  5,  5,  5 },
    /* e=PB */ { 2,  3,  4,  5,  5,  6,  6 },
};

/*
 * Kd 规则表
 *
 * 设计原则:
 *   1. |ec| 大 (系统运动速度快):
 *      → 取大 Kd (值=5~6)，提供足够阻尼防止超调
 *      → 例: 任意 e 且 ec=NB → Kd 列值 = 5~6
 *
 *   2. e≈ZO 且 |ec| 大 (在目标附近快速抖动):
 *      → 取最大 Kd (值=6)，快速平息振荡
 *      → 例: e=ZO 且 ec=NB → Kd_Rule[3][0] = 6
 *
 *   3. ec≈ZO (系统几乎静止):
 *      → 取最小 Kd (值=1)，此时 Kd×ec≈0，避免放大噪声
 *      → 例: 任意 e 且 ec=ZO → Kd 列值 = 1~2
 *
 * 参数映射: level=0 → Kd=0.05, level=6 → Kd=1.5
 *
 *        ec:  NB  NM  NS  ZO  PS  PM  PB
 */
static const uint8_t Kd_Rule[FUZZY_SET_SIZE][FUZZY_SET_SIZE] = {
    /* e=NB */ { 5,  4,  3,  1,  3,  4,  5 },
    /* e=NM */ { 5,  4,  3,  1,  3,  4,  5 },
    /* e=NS */ { 5,  5,  4,  2,  4,  5,  5 },
    /* e=ZO */ { 6,  5,  4,  1,  4,  5,  6 },
    /* e=PS */ { 5,  5,  4,  2,  4,  5,  5 },
    /* e=PM */ { 5,  4,  3,  1,  3,  4,  5 },
    /* e=PB */ { 5,  4,  3,  1,  3,  4,  5 },
};
static Fuzzy_PD_Controller pd_L1, pd_L2, pd_R1, pd_R2;

/* =====================================================================
 *  全局同步停机状态
 * ===================================================================== */
static Fuzzy_Sync_Stop_State sync_stop = {0, 0};  /**< 同步停机状态,上电时初始化为 {all_locked=0, count=0} */

/* =====================================================================
 *  内部函数实现
 * ===================================================================== */

/**
 * @brief  将精确浮点值量化为 7 级模糊索引 [0, 6]
 *
 * 量化公式:
 *   fv  = clamp(value / scale, -3.0, +3.0)
 *   idx = (int)(fv + 3.0)
 *
 * 映射关系 (以 FUZZY_E_SCALE=833.3 为例，e范围±2500):
 *   value ≤ -2500  → idx=0 (NB)
 *   value ≈ -1667  → idx=1 (NM)
 *   value ≈  -833  → idx=2 (NS)
 *   value ≈     0  → idx=3 (ZO)
 *   value ≈  +833  → idx=4 (PS)
 *   value ≈ +1667  → idx=5 (PM)
 *   value ≥ +2500  → idx=6 (PB)
 *
 * @param value  待量化的精确值 (误差脉冲数 或 误差变化率)
 * @param scale  量化比例系数 (FUZZY_E_SCALE 或 FUZZY_EC_SCALE)
 * @return int8_t  模糊等级索引，范围 [0, 6]
 *
 * [v2修正] 取整方式由截断改为四舍五入:
 *   旧实现 (int8_t)(fv+3.0) 对负数有偏置,例如:
 *     fv = -0.4 → idx = (int)(2.6) = 2 (NS)   ← 期望应为 ZO
 *     fv = +0.4 → idx = (int)(3.4) = 3 (ZO)   ← 正确
 *   导致小误差段规则选择左右不对称,加剧极限环。
 *   新实现使用 floorf(fv + 3.5f) 实现真正的四舍五入对齐。
 */
static int8_t fuzzify(float value, float scale)
{
    float fv = value / scale;
    int8_t  idx;

    /* 将模糊值限幅到 [-3.0, +3.0]，防止越界 */
    if (fv >  3.0f) fv =  3.0f;
    if (fv < -3.0f) fv = -3.0f;

    /* [v2] 四舍五入: floor(fv + 3.5) 等价于 round(fv) + 3 */
    idx = (int8_t)floorf(fv + 3.5f);
    if (idx < 0) idx = 0;
    if (idx > 6) idx = 6;
    return idx;
}

/**
 * @brief  模糊推理核心: 根据位置误差 e 和误差变化率 ec 实时整定 Kp、Kd
 *
 * 完整步骤:
 *   ① 调用 fuzzify() 将 e 和 ec 各量化为 [0,6] 的整数索引
 *   ② 以 (e_idx, ec_idx) 为坐标分别查 Kp_Rule、Kd_Rule，得到模糊等级 [0,6]
 *   ③ 对模糊等级做线性反模糊化，映射到物理参数范围:
 *        Kp = Kp_MIN + (Kp_MAX - Kp_MIN) × level / 6
 *           = 0.5   + 4.5 × level / 6     ∈ [0.5,  5.0]
 *        Kd = Kd_MIN + (Kd_MAX - Kd_MIN) × level / 6
 *           = 0.05  + 1.45 × level / 6    ∈ [0.05, 1.5]
 *
 * 示例 (以10ms中断、误差e=500脉冲、上周期误差600脉冲为例):
 *   e  = 500,  e_idx  = fuzzify(500,  833.3) = (int)(0.6+3) = 3 → ZO
 *   ec = 500-600 = -100, ec_idx = fuzzify(-100, 333.3) = (int)(-0.3+3) = 2 → NS
 *   level_Kp = Kp_Rule[3][2] = 2  → Kp = 0.5 + 4.5×2/6 = 2.0
 *   level_Kd = Kd_Rule[3][2] = 4  → Kd = 0.05 + 1.45×4/6 ≈ 1.02
 *
 * @param e       位置误差 (脉冲数)，= target_position - actual_position
 * @param ec      误差变化率 (脉冲/周期)，= e(k) - e(k-1)
 * @param kp_out  [输出] 整定后的比例增益 Kp ∈ [FUZZY_KP_MIN, FUZZY_KP_MAX]
 * @param kd_out  [输出] 整定后的微分增益 Kd ∈ [FUZZY_KD_MIN, FUZZY_KD_MAX]
 */
static void fuzzy_adjust_gains(float e, float ec, float *kp_out, float *kd_out)
{
    int8_t  e_idx  = fuzzify(e,  FUZZY_E_SCALE);
    int8_t  ec_idx = fuzzify(ec, FUZZY_EC_SCALE);
    float kp_lv  = (float)Kp_Rule[e_idx][ec_idx];   /* 规则表输出 0~6 */
    float kd_lv  = (float)Kd_Rule[e_idx][ec_idx];   /* 规则表输出 0~6 */

    /* 线性反模糊化: level=0 → 参数最小值, level=6 → 参数最大值 */
    *kp_out = FUZZY_KP_MIN + (FUZZY_KP_MAX - FUZZY_KP_MIN) * kp_lv / 6.0f;
    *kd_out = FUZZY_KD_MIN + (FUZZY_KD_MAX - FUZZY_KD_MIN) * kd_lv / 6.0f;
}

/**
 * @brief  [v13新增] 检查四轮是否都进入死区状态
 *
 * 返回值: 1=四轮都锁定 0=至少有一轮未锁定
 */
static uint8_t fuzzy_all_wheels_in_deadband(void)
{
    return (pd_L1.db_active && pd_L2.db_active &&
            pd_R1.db_active && pd_R2.db_active);
}

/**
 * @brief  更新全局同步停机状态
 *
 * 调用时机: 每个控制周期,在 Fuzzy_PID_Calculate(0xFF) 之后立即调用
 *
 * 逻辑流程:
 *   ① 检查四轮是否同时进死区
 *   ② 是 → sync_stop.db_all_enter_count++ (最多计数到 FUZZY_SYNC_STOP_DELAY)
 *   ③ 否 → 重置计数,清除 all_locked 标志
 *   ④ 当计数达到阈值 → 设置 all_locked=1,启动统一锁定
 *
 * 效果: 防止四轮停止不同步导致的扭矩失衡
 */
static void fuzzy_update_sync_stop_state(void)
{
#if !FUZZY_SYNC_STOP_ENABLE
    sync_stop.all_locked = 0;
    return;
#endif

    if (fuzzy_all_wheels_in_deadband()) {
        /* 四轮都进死区,开始计数 (原条件取反,为逻辑Bug) */
        if (sync_stop.db_all_enter_count < FUZZY_SYNC_STOP_DELAY) {
            sync_stop.db_all_enter_count++;
        }
        if (sync_stop.db_all_enter_count >= FUZZY_SYNC_STOP_DELAY) {
            sync_stop.all_locked = 1;  /* 激活同步锁定 */
        }
    }
    else {
        /* 任意轮出死区,立即解除同步锁定 */
        sync_stop.all_locked = 0;
        sync_stop.db_all_enter_count = 0;
    }
}

/**
 * @brief  单步位置式PD计算 (无积分)
 *
 * 公式:
 *   e(k)   = target_position - actual_position  (当前位置误差)
 *   ec(k)  = e(k) - e(k-1)                      (误差变化量，近似微分)
 *   u(k)   = Kp × e(k) + Kd × ec(k)             (PD输出)
 *   u(k)   = clamp(u(k), -pwm_max, +pwm_max)     (输出限幅)
 *
 * 关于"位置式PD"与"增量式PD"的区别:
 *   位置式: 输出 u 直接代表所需 PWM 绝对值
 *     → 当 e=0 时 u 自然归零，无需额外清零逻辑
 *     → 更适合位置控制场景
 *   增量式: 每步输出 Δu，需要 u(k)=u(k-1)+Δu 累积
 *     → 适合速度控制，但位置控制易产生积累漂移
 *
 * @param c  指向目标控制器实例的指针
 *
 * @note 函数末尾将 error_last 更新为本步 e，供下次调用计算 ec 使用。
 */
static void pd_step(Fuzzy_PD_Controller *c)
{
    /* ① 计算当前误差 */
    float e  = (float)(c->target_position - c->actual_position);
    float abs_e = fabsf(e);

    /*
     * [v12] 上电/重设目标后首周期跳过:
     *   首次进入时 actual_position 可能尚未由 Calculate() 从编码器更新过,
     *   或者编码器累计值在上电瞬间存在残留(未清零),
     *   此时计算的 e 不可信。该周期只把 error_last 同步为当前 e、
     *   清零输出、跳过整套 PID 计算,保证下一周期从干净状态启动。
     */
    if (c->first_cycle)
    {
        c->first_cycle = 0;
        c->error_last  = e;        /* 微分冲击预防:e_last=e → 下一周期 ec=0 */
        c->ec_filt     = 0.0f;
        c->integral    = 0.0f;
        c->output      = 0.0f;
        c->db_active   = 0;
        c->db_steady_count = 0;
        return;                    /* 首周期不输出 */
    }

    /*
     * [v6] 死区状态锁存机制
     *
     *   状态1: db_active=1 (锁定态)
     *     输出强制 0,直到 |e| > DB_EXIT 才解锁
     *
     *   状态2: db_active=0 (正常态)
     *     连续 DB_HOLD_CYCLES 周期 |e| < DB_ENTER 后转为锁定
     *
     *   关键改进对比 v5:
     *     - 滞回机制: ENTER=8, EXIT=30,  8~30脉冲扰动被忽略
     *     - 持续判定: 5周期(50ms)真到位才锁,避免瞬时穿越误锁
     *     - 不再重置 ec_filt: 出区时模糊推理感知系统状态正确,
     *                         避免 v5 那种"冷启动满前馈"形成极限环
     */
    if (c->db_active) {
        if (abs_e > (float)FUZZY_DB_EXIT) {
            /* 偏差超过出区阈值,解锁 */
            c->db_active = 0;
            c->db_steady_count = 0;
            /* [v7] 解锁瞬间不重置 I — 累积的 I 反映了静态偏置的方向,
             *      可作为出区瞬间的"前馈预估",有助于快速重新跟踪。
             *      若长时间锁定后扰动方向反转,I 会被新误差自然修正。 */
        }
        else
        {
            /* 锁定状态:强制零输出,平滑过渡(slew limit 仍生效) */
            float target_out = 0.0f;
            float delta = target_out - c->output;
            if (delta >  FUZZY_PWM_SLEW_MAX) delta =  FUZZY_PWM_SLEW_MAX;
            if (delta < -FUZZY_PWM_SLEW_MAX) delta = -FUZZY_PWM_SLEW_MAX;
            c->output += delta;
            c->error_last = e;
            /* [v7] 锁定状态下积分缓慢衰减,防止扰动期间累积过大,
             *      解锁瞬间 I 主导输出造成冲击。每周期衰减 5%,
             *      持续锁定 60 周期后 I 衰减到原值 5% 以下。 */
            c->integral *= 0.95f;
            return;
        }
    }
    else
    {
        /* 正常态:检查是否进入锁定 */
        if (abs_e < (float)FUZZY_DB_ENTER) {
            c->db_steady_count++;
            if (c->db_steady_count >= FUZZY_DB_HOLD_CYCLES) {
                c->db_active = 1;
                /* 不立即清零,通过下一周期 slew limit 平滑降到 0 */
            }
        } else {
            c->db_steady_count = 0;
        }
    }

    /* ② 计算误差变化率 (离散微分) */
    float ec_raw = e - c->error_last;

    /* ec 一阶低通滤波 */
    c->ec_filt = FUZZY_EC_FILTER_ALPHA * c->ec_filt
               + (1.0f - FUZZY_EC_FILTER_ALPHA) * ec_raw;
    float ec   = c->ec_filt;

    /* ③ 模糊推理更新 Kp、Kd */
    fuzzy_adjust_gains(e, ec, &c->Kp, &c->Kd);

    int integral_active = (abs_e < FUZZY_I_RANGE);
    if (integral_active) {
        c->integral += e;
        float i_max_accum = FUZZY_I_OUT_MAX / FUZZY_KI;
        if (c->integral >  i_max_accum) c->integral =  i_max_accum;
        if (c->integral < -i_max_accum) c->integral = -i_max_accum;
    }
    float u_i = FUZZY_KI * c->integral;

    float u_target = c->Kp * e + c->Kd * ec + u_i;

    {
        float ff_ratio = abs_e / FUZZY_E_FF_FULL;
        if (ff_ratio > 1.0f) ff_ratio = 1.0f;
        float ff = (float)FUZZY_FRICTION_FF * ff_ratio;
        if (e > 0.0f) u_target += ff;
        else          u_target -= ff;
    }

    /* [v14] 减速区比例 PWM 上限: 当剩余距离 < decel_start 时线性降低输出天花板 */
    float eff_max = c->pwm_max;
    if (c->decel_start > 0.0f && abs_e < c->decel_start) {
        float decel_cap = c->pwm_max * (abs_e / c->decel_start);
        if (decel_cap < FUZZY_DECEL_MIN_PWM) decel_cap = FUZZY_DECEL_MIN_PWM;
        if (decel_cap < eff_max) eff_max = decel_cap;
    }

    int saturated = 0;
    if (u_target >  eff_max) { u_target =  eff_max; saturated = 1; }
    if (u_target < -eff_max) { u_target = -eff_max; saturated = 1; }

    if (saturated && integral_active) {
        if ((c->integral > 0 && e > 0) || (c->integral < 0 && e < 0)) {
            c->integral -= e;
        }
    }

    {
        float delta = u_target - c->output;
        if (delta >  FUZZY_PWM_SLEW_MAX) delta =  FUZZY_PWM_SLEW_MAX;
        if (delta < -FUZZY_PWM_SLEW_MAX) delta = -FUZZY_PWM_SLEW_MAX;
        c->output += delta;
    }

    c->error_last = e;
}

/**
 * @brief  初始化单个 Fuzzy_PD_Controller 实例
 *
 * 写入内容:
 *   - Kp = FUZZY_KP_BASE (2.0),  Kd = FUZZY_KD_BASE (0.3)
 *   - error_last = 0,  output = 0
 *   - pwm_max = FUZZY_PWM_MAX_OUT
 *   - target_position = 0,  actual_position = 0
 *   - motor_id 对应逻辑轮号
 *
 * @param c         控制器实例指针
 * @param motor_id  电机通道 ID (FUZZY_POS_PID_L1/L2/R1/R2)
 */
static void pd_ctrl_init(Fuzzy_PD_Controller *c, uint8_t motor_id)
{
    c->Kp              = FUZZY_KP_BASE;
    c->Kd              = FUZZY_KD_BASE;
    c->error_last      = 0.0f;
    c->ec_filt         = 0.0f;
    c->integral        = 0.0f;
    c->output          = 0.0f;
    c->pwm_max         = FUZZY_PWM_MAX_OUT;
    c->target_position = 0;
    c->actual_position = 0;
    c->motor_id        = motor_id;
    c->db_active       = 0;
    c->db_steady_count = 0;
    c->first_cycle     = 1;
    c->decel_start     = 0.0f;
}
void Fuzzy_PID_Init(void)
{
    pd_ctrl_init(&pd_L1, FUZZY_POS_PID_L1);
    pd_ctrl_init(&pd_L2, FUZZY_POS_PID_L2);
    pd_ctrl_init(&pd_R1, FUZZY_POS_PID_R1);
    pd_ctrl_init(&pd_R2, FUZZY_POS_PID_R2);

    /* 初始化全局同步停机状态 */
    sync_stop.all_locked = 0;
    sync_stop.db_all_enter_count = 0;
}

void Fuzzy_PID_Set_Target(uint8_t id, int32_t target_pos)
{
    Fuzzy_PD_Controller *c = NULL;
    int32_t cur_pos = 0;

    if      (id == FUZZY_POS_PID_L1)
    {
        c = &pd_L1; cur_pos = Get_Motor_Position(FUZZY_POS_PID_L1);
    }
    else if (id == FUZZY_POS_PID_L2)
    {
        c = &pd_L2; cur_pos = Get_Motor_Position(FUZZY_POS_PID_L2);
    }
    else if (id == FUZZY_POS_PID_R1)
    {
        c = &pd_R1; cur_pos = Get_Motor_Position(FUZZY_POS_PID_R1);
    }
    else if (id == FUZZY_POS_PID_R2)
    {
        c = &pd_R2; cur_pos = Get_Motor_Position(FUZZY_POS_PID_R2);
    }
    if (c == NULL) return;

    /*
     * [v12] 同步采样当前编码器值,作为 Set_Target 时的 actual_position 基线。
     *   不依赖下次 Calculate() 才更新 actual_position,确保下面的
     *   error_last 预置使用与 target 同时刻的真实编码器值,
     *   避免上电瞬间 actual_position=0 但编码器实际已有计数导致的
     *   "首次微分冲击 / 反转推力"。
     */
    c->actual_position = cur_pos;
    c->target_position = target_pos;

    /* [v14] 计算减速起始阈值: 总行程 × DECEL_RATIO */
    {
        int32_t dist = target_pos - cur_pos;
        if (dist < 0) dist = -dist;
        float zone = (float)dist * FUZZY_DECEL_RATIO;
        if (zone < FUZZY_DECEL_MIN_ZONE) zone = FUZZY_DECEL_MIN_ZONE;
        c->decel_start = zone;
    }

    /*
     * 微分冲击抑制 (Derivative Kick Prevention):
     *   预置后下一步 ec = e(k) - e(k) = 0,等第二步才有正常的微分响应。
     *   注: 因为已先同步 actual_position = 真实编码器值,这里的 e
     *       是真实初始误差,不会再因编码器跳变产生反向 ec。
     */
    c->error_last = (float)(target_pos - c->actual_position);

    c->integral = 0.0f;
    c->first_cycle    = 1;
    c->ec_filt        = 0.0f;
    c->output         = 0.0f;
    c->db_active      = 0;
    c->db_steady_count = 0;
}


/**
 * @brief  模糊PD主计算函数，必须在定时中断中周期调用
 * 内部 pd_step 执行流程 (每路相同):
 *   e  = target_position - actual_position  (脉冲数，可正可负)
 *   ec = e - error_last                     (本周期误差变化量)
 *   → fuzzy_adjust_gains(e, ec) → Kp, Kd   (查表整定)
 *   output = Kp×e + Kd×ec                  (位置式PD)
 *   output = clamp(output, -8000, +8000)    (限幅)
 *   error_last = e                          (保存供下周期使用)
 * 注意:
 *   ① 必须在 Encoder_Speed_PID_Update() 之后调用，否则读到上周期旧值。
 *   ② 调用周期建议 5~20 ms；过短增加CPU负担，过长控制精度下降。
 *   ③ 不调用 Drive_Motor 时，output 仍正常更新，可用于调试读取。
 */
void Fuzzy_PID_Calculate(uint8_t id)
{
    if (id == FUZZY_POS_PID_L1 || id == 0xFF)
    {
        pd_L1.actual_position = Get_Motor_Position(FUZZY_POS_PID_L1);
        pd_step(&pd_L1);
    }
    if (id == FUZZY_POS_PID_L2 || id == 0xFF)
    {
        pd_L2.actual_position = Get_Motor_Position(FUZZY_POS_PID_L2);
        pd_step(&pd_L2);
    }
    if (id == FUZZY_POS_PID_R1 || id == 0xFF)
    {
        pd_R1.actual_position = Get_Motor_Position(FUZZY_POS_PID_R1);
        pd_step(&pd_R1);
    }
    if (id == FUZZY_POS_PID_R2 || id == 0xFF)
    {
        pd_R2.actual_position = Get_Motor_Position(FUZZY_POS_PID_R2);
        pd_step(&pd_R2);
    }

    /* [v13新增] 当计算全部四轮时,更新全局同步停机状态 */
    if (id == 0xFF)
    {
        fuzzy_update_sync_stop_state();
    }
}

/**
 * @brief  获取指定电机最新的 PD 输出值（不触发重新计算）
 *
 * 功能:
 *   返回上一次 Fuzzy_PID_Calculate() 执行后存入 output 的结果，
 *   封装为 Cascade_PID_Output 结构体。
 *
 * 参数:
 *   @param id  电机通道 (FUZZY_POS_PID_L1/L2/R1/R2)
 *
 * 返回值:
 *   Cascade_PID_Output 结构体:
 *     .speed_out     外环输出值，限幅见 FUZZY_PWM_MAX_OUT
 *                    正值 → 正转，负值 → 反转，绝对值 = 占空比
 *     .position_out  本版本始终为 0.0f（保留字段，兼容旧接口）
 *
 * 注意:
 *   若在两次 Calculate() 之间多次调用，返回值不变（无副作用）。
 */
Cascade_PID_Output Fuzzy_PID_Get_Output(uint8_t id)
{
    Cascade_PID_Output out = {0.0f, 0.0f};

    if      (id == FUZZY_POS_PID_L1)
    {
        out.speed_out = pd_L1.output;
    }
    else if (id == FUZZY_POS_PID_L2)
    {
        out.speed_out = pd_L2.output;
    }
    else if (id == FUZZY_POS_PID_R1)
    {
        out.speed_out = pd_R1.output;
    }
    else if (id == FUZZY_POS_PID_R2)
    {
        out.speed_out = pd_R2.output;
    }

    return out;
}

/**
 * @brief  [v11 新增] 查询指定通道外环位置环是否处于死区锁定状态
 *
 * 死区锁定条件: 连续 FUZZY_DB_HOLD_CYCLES 周期内 |e| < FUZZY_DB_ENTER。
 * 锁定后位置环输出会被强制为 0,直到 |e| 超过 FUZZY_DB_EXIT 才解锁。
 *
 * 级联架构下用法: 锁定时禁用整条链路 (内环不计算 + PWM=0)。
 */
uint8_t Fuzzy_PID_Is_Locked(uint8_t id)
{
    if      (id == FUZZY_POS_PID_L1) return pd_L1.db_active;
    else if (id == FUZZY_POS_PID_L2) return pd_L2.db_active;
    else if (id == FUZZY_POS_PID_R1) return pd_R1.db_active;
    else if (id == FUZZY_POS_PID_R2) return pd_R2.db_active;
    return 0;
}

/**
 * @brief  [v13 新增] 获取指定通道当前位置误差
 *
 * 误差 = target_position - actual_position
 * 正值表示尚未到达目标, 负值表示已超过目标。
 */
float Fuzzy_PID_Get_Error(uint8_t id)
{
    if      (id == FUZZY_POS_PID_L1) return (float)(pd_L1.target_position - pd_L1.actual_position);
    else if (id == FUZZY_POS_PID_L2) return (float)(pd_L2.target_position - pd_L2.actual_position);
    else if (id == FUZZY_POS_PID_R1) return (float)(pd_R1.target_position - pd_R1.actual_position);
    else if (id == FUZZY_POS_PID_R2) return (float)(pd_R2.target_position - pd_R2.actual_position);
    return 0.0f;
}

/**
 * @brief  [v13 新增] 强制解除指定通道的死区锁定状态
 *
 * 重置 db_active=0 和 db_steady_count=0, 使该通道从锁定态回到正常追踪态。
 * 解锁后 pd_step() 会立即基于当前误差重新计算 PD 输出,
 * error_last、ec_filt 等历史状态在锁定期间已被持续更新, 因此
 * 解锁瞬间的微分项 ec 不会产生跳变。
 *
 * 配合 PID.c 中的全局同步停机机制:
 *   每周期先 Force_Unlock(0xFF) → 四轮独立追踪 → 检查同步条件 → 满足则统一停机
 */
void Fuzzy_PID_Force_Unlock(uint8_t id)
{
    if (id == FUZZY_POS_PID_L1 || id == 0xFF) { pd_L1.db_active = 0; pd_L1.db_steady_count = 0; }
    if (id == FUZZY_POS_PID_L2 || id == 0xFF) { pd_L2.db_active = 0; pd_L2.db_steady_count = 0; }
    if (id == FUZZY_POS_PID_R1 || id == 0xFF) { pd_R1.db_active = 0; pd_R1.db_steady_count = 0; }
    if (id == FUZZY_POS_PID_R2 || id == 0xFF) { pd_R2.db_active = 0; pd_R2.db_steady_count = 0; }
}
void Clear_Motor_Position(uint8_t id)
{
    if (id == FUZZY_POS_PID_L1 || id == 0xFF) {
        origin[FUZZY_POS_PID_L1] = total[FUZZY_POS_PID_L1];
        pd_L1.actual_position = 0;       /* [v12] 同步清零控制器内部副本 */
        pd_L1.target_position = 0;       /* [v12] */
        pd_L1.error_last     = 0.0f;
        pd_L1.ec_filt        = 0.0f;    /* [v2] */
        pd_L1.integral       = 0.0f;    /* [v7] */
        pd_L1.output         = 0.0f;
        pd_L1.db_active      = 0;       /* [v6] */
        pd_L1.db_steady_count = 0;      /* [v6] */
        pd_L1.first_cycle    = 1;       /* [v12] 重置首周期标志 */
        pd_L1.soft_start_cnt = 0;       /* [v12] 重置软启动计数 */
        pd_L1.decel_start    = 0.0f;    /* [v14] 重置减速阈值 */
    }
    if (id == FUZZY_POS_PID_L2 || id == 0xFF) {
        origin[FUZZY_POS_PID_L2] = total[FUZZY_POS_PID_L2];
        pd_L2.actual_position = 0;
        pd_L2.target_position = 0;
        pd_L2.error_last     = 0.0f;
        pd_L2.ec_filt        = 0.0f;    /* [v2] */
        pd_L2.integral       = 0.0f;    /* [v7] */
        pd_L2.output         = 0.0f;
        pd_L2.db_active      = 0;       /* [v6] */
        pd_L2.db_steady_count = 0;      /* [v6] */
        pd_L2.first_cycle    = 1;       /* [v12] */
        pd_L2.soft_start_cnt = 0;       /* [v12] */
        pd_L2.decel_start    = 0.0f;    /* [v14] */
    }
    if (id == FUZZY_POS_PID_R1 || id == 0xFF) {
        origin[FUZZY_POS_PID_R1] = total[FUZZY_POS_PID_R1];
        pd_R1.actual_position = 0;
        pd_R1.target_position = 0;
        pd_R1.error_last     = 0.0f;
        pd_R1.ec_filt        = 0.0f;    /* [v2] */
        pd_R1.integral       = 0.0f;    /* [v7] */
        pd_R1.output         = 0.0f;
        pd_R1.db_active      = 0;       /* [v6] */
        pd_R1.db_steady_count = 0;      /* [v6] */
        pd_R1.first_cycle    = 1;       /* [v12] */
        pd_R1.soft_start_cnt = 0;       /* [v12] */
        pd_R1.decel_start    = 0.0f;    /* [v14] */
    }
    if (id == FUZZY_POS_PID_R2 || id == 0xFF) {
        origin[FUZZY_POS_PID_R2] = total[FUZZY_POS_PID_R2];
        pd_R2.actual_position = 0;
        pd_R2.target_position = 0;
        pd_R2.error_last     = 0.0f;
        pd_R2.ec_filt        = 0.0f;    /* [v2] */
        pd_R2.integral       = 0.0f;    /* [v7] */
        pd_R2.output         = 0.0f;
        pd_R2.db_active      = 0;       /* [v6] */
        pd_R2.db_steady_count = 0;      /* [v6] */
        pd_R2.first_cycle    = 1;       /* [v12] */
        pd_R2.soft_start_cnt = 0;       /* [v12] */
        pd_R2.decel_start    = 0.0f;    /* [v14] */
    }
}

uint8_t Fuzzy_PID_SyncLocked(void) { return sync_stop.all_locked; }
