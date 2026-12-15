#ifndef FUZZY_PID_H
#define FUZZY_PID_H

#include <stdint.h>
#include <stddef.h>

/* =====================================================================
 *  电机通道 ID
 *
 *  用于所有函数的 id 参数，指定操作哪路电机。
 *  0xFF 是广播值，表示"全部4路"，仅 Fuzzy_PID_Calculate 和
 *  Clear_Motor_Position 支持。
 * ===================================================================== */
#define FUZZY_POS_PID_L1    0u   /**< 左前电机 (Left-Front)  */
#define FUZZY_POS_PID_L2    1u   /**< 左后电机 (Left-Rear)   */
#define FUZZY_POS_PID_R1    2u   /**< 右前电机 (Right-Front) */
#define FUZZY_POS_PID_R2    3u   /**< 右后电机 (Right-Rear)  */

/* =====================================================================
 *  编码器参数
 * ===================================================================== */
#define ENCODER_RESOLUTION  1024u
/**< 编码器轴每转脉冲数: 1024线 × 4倍频(A+B正交) = 4096 脉冲/转 */
#define PULSE_PER_REV       (ENCODER_RESOLUTION * 4u)

/* =====================================================================
 *  模糊量化参数
 *
 *  量化公式: fuzzy_val = clamp(精确值 / SCALE, -3.0, +3.0)
 *  量化索引: idx = (int)(fuzzy_val + 3.0)  ∈ [0, 6]
 *
 *  FUZZY_E_SCALE = 833.3:
 *    ±2500 脉冲以内按7级线性量化，超出则限幅到最大等级(NB/PB)，
 *    仍能输出最大 Kp 驱动电机，不影响大误差时的全速响应。
 *    覆盖约 ±0.6 转，适合精确定位场景。
 *    若需要更大行程的精细调节，可增大此值。
 *
 *  FUZZY_EC_SCALE = 33.3:  [v2修正]
 *    ±100 脉冲/周期的误差变化率按7级量化。
 *    1024线编码器10ms周期下,稳态段 ec 通常在 ±5~50 范围,
 *    旧值 333.3 导致 ec_idx 长期卡在 ZO,Kd 在小误差段几乎不工作。
 *    降至 33.3 后,±100 脉冲/周期即可让 Kd 走到满量程,有效抑制振荡。
 * ===================================================================== */
#define FUZZY_SET_SIZE      7u        /**< 模糊等级数 (NB NM NS ZO PS PM PB) */
#define FUZZY_E_SCALE       833.3f    /**< 误差量化比例 (±2500脉冲 → ±3.0)  */
#define FUZZY_EC_SCALE      33.3f     /**< 误差变化率量化比例 (±100 → ±3.0)  [v2: 333.3→33.3] */

/* =====================================================================
 *  PD 参数范围
 *
 *  BASE 值为初始值（上电后写入控制器），之后每周期由模糊推理覆盖。
 *  MIN/MAX 是模糊推理输出的物理限幅，防止增益过小（响应迟钝）或
 *  过大（振荡失稳）。
 *
 *  Kp 物理含义:
 *    u = Kp × e，当 e = PWM_MAX/Kp_MAX 时输出饱和。
 *    Kp_MAX=5.0 时，e≥1600脉冲(约0.4转)即全速。
 *    Kp_MIN=0.5 时，e≥16000脉冲(约4转)才全速（细腻控制区间更宽）。
 *
 *  Kd 物理含义:
 *    Kd × ec 提供阻尼力，ec 为每周期误差变化量（近似速度）。
 *    Kd_MAX=1.5 时，ec=500脉冲/周期 贡献 750 PWM（约9%满量程）。
 * ===================================================================== */
#define FUZZY_KP_BASE       2.0f    /**< Kp 初始值                    */
#define FUZZY_KD_BASE       0.3f    /**< Kd 初始值                    */
#define FUZZY_KP_MIN        0.05f   /**< Kp 模糊输出下限 [v2: 0.5→0.05] */
#define FUZZY_KP_MAX        5.0f    /**< Kp 模糊输出上限               */
#define FUZZY_KD_MIN        0.05f   /**< Kd 模糊输出下限               */
#define FUZZY_KD_MAX        1.5f    /**< Kd 模糊输出上限               */

/* =====================================================================
 *  积分项参数 [v7新增]
 *
 *  作用: 消除纯 PD 在长持续扰动下的稳态静差。
 *
 *  设计选择:
 *    Ki 不参与模糊整定 — 设为固定常数,简化调参
 *    Ki 项的贡献 = Ki × Σe × dt,其中 dt 已隐含在采样周期里
 *
 *  数值范围:
 *    0.001 ~ 0.005  — 弱积分,主要靠 P 收敛,适合短行程
 *    0.005 ~ 0.020  — [v7默认] 中等积分,平衡静差消除速度和稳定性
 *    0.020 ~ 0.050  — 强积分,长行程必备,但调参余量小
 *    > 0.05         — 极易振荡,不推荐
 *
 *  I_RANGE: 条件积分阈值
 *    仅 |e| < I_RANGE 时积分项才累加。
 *    避免大误差段 P 已饱和限幅,I 还在堆积造成"积分饱和(windup)"
 *    导致进入小误差区后严重超调。
 * ===================================================================== */
#define FUZZY_KI            0.010f      /**< 积分系数 (固定值,不模糊整定) */
#define FUZZY_I_RANGE       300.0f      /**< 积分起作用的误差范围 (脉冲)   */
#define FUZZY_I_OUT_MAX     400.0f      /**< 积分项贡献的 PWM 上限         */

/* =====================================================================
 *  位置死区 [v2新增]
 *
 *  当 |e| < FUZZY_DEADBAND_PULSE 时直接输出 0,避免:
 *    - RC380 齿轮箱回程间隙(典型 ±2~10 脉冲)导致的小幅抖动
 *    - 静摩擦下"推不动—猛推—冲过—反向"极限环
 *  8 脉冲 ≈ 0.7°,符合大多数定位精度要求。如需更高精度,请配合
 *  电机刹车策略或前馈补偿,而不是简单缩小死区。
 * ===================================================================== */
/* =====================================================================
 *  死区与锁存机制 [v2引入死区, v6改为状态锁存]
 *
 *  状态机两态:
 *    DZ_INACTIVE - 正常控制态, 执行 PD + 前馈
 *    DZ_ACTIVE   - 锁定态, 输出强制 0
 *
 *  状态转移:
 *    INACTIVE → ACTIVE :  连续 DB_HOLD_CYCLES 个周期 |e| < DB_ENTER
 *    ACTIVE → INACTIVE :  |e| > DB_EXIT (单周期触发)
 *
 *  滞回宽度 = DB_EXIT - DB_ENTER, 物理含义为"扰动免疫带":
 *    锁定后 8~30 脉冲范围的位置漂移被完全忽略,不会唤醒电机。
 * ===================================================================== */
#define FUZZY_DB_ENTER         40       /**< [v11: 8→40] 进死区阈值 (脉冲) — 容忍 ±40 残差 */
#define FUZZY_DB_EXIT          80       /**< [v11: 30→80] 出死区阈值 (脉冲, 必须>ENTER) — 滞回带 ±40 */
#define FUZZY_DB_HOLD_CYCLES    5       /**< 进死区持续周期 (10ms周期=50ms) */

/* =====================================================================
 *  [v12] 上电软启动参数
 *
 *  作用: 系统初始化或调用 Set_Target 后,前 N 个周期内 PWM 输出
 *        按 ramp 系数 (cycle_count / SOFT_START_CYCLES) 线性放大,
 *        确保即便积分残留、方向反接、编码器跳变等异常情况存在,
 *        电机也以可控速率启动而非瞬间猛冲。
 *
 *  参数推荐:
 *    20~30 周期 (200~300ms): 典型设置,启动平滑且响应不迟钝
 *    50+ 周期 (500ms+):       极保守,适合大惯量负载或调试阶段
 *    0:                       禁用软启动 (兼容旧行为)
 * ===================================================================== */
#define FUZZY_SOFT_START_CYCLES 25      /**< [v12新增] 上电/重设目标后软启动周期数 */

/* 兼容旧宏: 部分用户代码可能引用 FUZZY_DEADBAND_PULSE,保留为 ENTER 别名 */
#define FUZZY_DEADBAND_PULSE  FUZZY_DB_ENTER

/* =====================================================================
 *  PWM 变化率限制 (Slew Rate Limit) [v6新增]
 *
 *  目的: 限制相邻周期 PWM 变化幅度,实现"输出无突变",
 *        避免对电机驱动器、电流回路、机械传动产生冲击。
 *
 *  机制: u(k) = u_pd_raw, 但若 |u(k) - u(k-1)| > MAX_DELTA,
 *        则 u(k) = u(k-1) ± MAX_DELTA
 *
 *  数值参考 (10ms 周期, PWM_MAX=1000):
 *    100  — 强限速,从0到满量程需 100ms (10步)
 *    200  — [v6默认] 中等限速,50ms 到满量程
 *    400  — 弱限速,25ms 到满量程
 *    >=2000  — 等同关闭限速 (单周期就能从+1000跳到-1000)
 *
 *  调参提示:
 *    电机/驱动器有冲击声/抖动 → 减小 MAX_DELTA
 *    响应迟缓 / 大误差段动力不足 → 加大 MAX_DELTA
 *
 *  注意: 本机制会让"瞬时大误差跟踪能力"略下降, 用 200 是平衡点。
 *        如果应用对响应速度极其敏感, 设为 1000 (本周期允许最大跳变)
 *        即可关闭此功能。
 * ===================================================================== */
#define FUZZY_PWM_SLEW_MAX    500.0f     /**< [v6新增, v8: 200→500] 级联模式下限制目标速度变化率,放宽 */

/* =====================================================================
 *  [v14新增] 平滑减速区参数
 *
 *  机制: 在 Fuzzy_PID_Set_Target() 时，按总行程乘以 DECEL_RATIO 计算
 *        减速起始阈值 (decel_start)，存入控制器实例。
 *        在 pd_step() 中，当剩余距离 abs_e < decel_start 时，
 *        对 u_target 施加比例上限:
 *          eff_max = pwm_max × (abs_e / decel_start)
 *          eff_max ≥ DECEL_MIN_PWM  (保底，确保能克服静摩擦)
 *
 *  示例 (目标=10240, pwm_max=1600):
 *    decel_start = 10240 × 0.25 = 2560 脉冲
 *    e=2560: eff_max=1600 (全速)
 *    e=1280: eff_max=800
 *    e=640:  eff_max=400
 *    e=80:   eff_max=50 → 保底到 300
 *
 *  调参:
 *    DECEL_RATIO   — 减小=减速晚, 增大=减速早 (推荐 0.15~0.35)
 *    DECEL_MIN_PWM — 小于静摩擦启动 PWM 则停不到位, 需与 FRICTION_FF 匹配
 * ===================================================================== */
#define FUZZY_DECEL_RATIO     0.25f    /**< [v14] 总行程的25%处开始减速 */
#define FUZZY_DECEL_MIN_PWM   300.0f   /**< [v14] 减速区 PWM 下限，确保克服静摩擦 */
#define FUZZY_DECEL_MIN_ZONE  80.0f    /**< [v14] 减速区最小宽度（脉冲），防止极短行程减速区过窄 */

/* =====================================================================
 *  ec 一阶低通滤波系数 [v2 引入,v5 提为宏]
 *
 *  滤波公式: ec_filt = α × ec_filt + (1-α) × ec_raw
 *  时间常数(周期数): τ ≈ 1/(1-α)
 *
 *  v5 默认 0.5 (τ=2 周期):
 *    比 v2 的 0.7 (τ=3.3) 更小,降低 Kd 反馈相位滞后,
 *    避免与机械响应耦合形成自激振荡。
 *
 *  调参参考:
 *    0.0  — 不滤波,纯 ec_raw,适合无量化噪声的理想电机(实际不存在)
 *    0.3  — 弱滤波,响应最快,但易受编码器噪声影响
 *    0.5  — [v5默认] 平衡点,适合 1024 线编码器 + 10ms 周期
 *    0.7  — [v2默认] 强滤波,适合低分辨率编码器或高噪声环境
 *    0.9  — 极强滤波,Kd 几乎失效,不推荐
 * ===================================================================== */
#define FUZZY_EC_FILTER_ALPHA  0.5f

/* =====================================================================
 *  摩擦前馈 [v3新增, v4改为渐进式]
 *
 *  作用机制 (v4):
 *    在死区外按误差大小渐进叠加 PWM 偏置:
 *      ff = FRICTION_FF × clamp(|e| / E_FF_FULL, 0, 1)
 *    符号跟随误差方向。物理含义:
 *      远端 (|e| ≥ E_FF_FULL): 满量程前馈,顶开静摩擦,与 v3 等效
 *      近端 (|e| <  E_FF_FULL): 前馈按比例减弱,避免一步跨过死区
 *
 *  叠加位置: pd_step 中死区判断之后、输出限幅之前
 *  进入死区后 output 被强制为 0,前馈自动失效。
 *
 *  数值参考:
 *    FRICTION_FF: 150~300 — RC380 + 普通齿轮箱常见区间
 *    E_FF_FULL:   50~150  — "温柔接近"区域宽度
 *    设 FRICTION_FF=0 即关闭前馈 (退化为 v2)
 *
 *  调参逻辑:
 *    稳态有静差 (停在死区外)        → 加大 FRICTION_FF
 *    接近目标时小幅过冲来回         → 减小 FRICTION_FF 或加大 E_FF_FULL
 *    远端响应迟缓 / 阶梯式爬升明显   → 减小 E_FF_FULL
 * ===================================================================== */
#define FUZZY_FRICTION_FF     200
#define FUZZY_E_FF_FULL       40.0f       /**< [v4新增, v5: 80→35] 前馈满量程的误差阈值 */

/* =====================================================================
 *  输出限幅
 *
 *  Motor_Set() 接受 [-10000, +10000] 对应 0%~100% 占空比。
 *  此处设为 8000（80%），预留 20% 余量给电机启动过冲，
 *  避免长时间满占空比损伤驱动器。
 * ===================================================================== */
#define FUZZY_PWM_MAX_OUT   1600.0f

/* =====================================================================
 *  [v13新增] 全局同步停机机制 — 确保四轮同时停止
 *
 *  设计原理:
 *    ① db_all_enter_count: 所有四轮同时在死区内的计数周期
 *    ② 当四轮都进死区且保持稳定 ≥ HOLD_CYCLES 时,设置 all_locked=1
 *    ③ all_locked=1 时,四个控制器的输出统一被重置为 0
 *    ④ 任意一轮偏出死区,all_locked=0,恢复独立控制
 *
 *  问题解决:
 *    原方案: 各轮独立判断死区,可能出现错开 1-20ms 的锁定时刻
 *            导致四轮停止不同步,产生扭矩失衡
 *    本方案: 全局检查四轮状态,所有轮同时进死区后才统一锁定
 *            确保停止时的机械应力最小化
 *
 *  参数:
 *    FUZZY_SYNC_STOP_ENABLE  — 是否启用 (0=禁用, 1=启用)
 *    FUZZY_SYNC_STOP_DELAY   — 同步锁定延迟 (单位:周期,与FUZZY_DB_HOLD_CYCLES相同)
 * ===================================================================== */
#define FUZZY_SYNC_STOP_ENABLE   1      /**< [v13新增] 启用全局同步停机 (推荐=1) */
#define FUZZY_SYNC_STOP_DELAY    5      /**< [v13新增] 四轮全进死区后延迟锁定周期数 (10ms) */

/**
 * @brief [v13新增] 全局同步停机状态管理结构
 *
 * 字段说明:
 *   all_locked           — 同步锁定状态: 0=独立控制 1=四轮同步停止
 *   db_all_enter_count   — 四轮全在死区的连续周期计数 (0~FUZZY_SYNC_STOP_DELAY)
 */
typedef struct {
    uint8_t  all_locked;          /**< 同步锁定标志: 1=启动同步停机 0=正常独立控制 */
    uint8_t  db_all_enter_count;  /**< 四轮全进死区的连续周期数 */
} Fuzzy_Sync_Stop_State;


/* =====================================================================
 *  数据结构
 * ===================================================================== */

/**
 * @brief 单路模糊PD控制器实例
 *
 * 每路电机对应一个实例（pd_L1/pd_L2/pd_R1/pd_R2），
 * 所有字段由控制函数自动管理，外部通常无需直接访问。
 *
 * 字段说明:
 *   Kp, Kd          每周期由 fuzzy_adjust_gains() 写入新值
 *   error_last       上周期误差，用于计算 ec = e(k)-e(k-1)
 *   output           上次 pd_step() 计算的 PWM 输出值
 *   pwm_max          输出限幅，固定为 FUZZY_PWM_MAX_OUT
 *   target_position  目标脉冲数，由 Fuzzy_PID_Set_Target() 写入
 *   actual_position  当前脉冲数，由 Fuzzy_PID_Calculate() 从编码器读入
 *   motor_id         通道号，用于调试识别
 */
typedef struct {
    float   Kp;
    float   Kd;
    float   error_last;
    float   ec_filt;          /**< [v2] ec 一阶低通滤波器状态值       */
    float   integral;         /**< [v7] 积分项累加器                  */
    float   output;
    float   pwm_max;
    int32_t   target_position;
    int32_t   actual_position;
    uint8_t   motor_id;
    uint8_t   db_active;        /**< [v6] 死区锁定状态: 0=正常 1=锁定   */
    uint8_t   db_steady_count;  /**< [v6] 连续在死区内的周期计数        */
    uint8_t   first_cycle;      /**< [v12] 上电/Set_Target 后首周期标志 */
    uint16_t  soft_start_cnt;   /**< [v12] 软启动计数器 (单位:周期)     */
    uint16_t  soft_start_max;   /**< [v12] 软启动总周期数 (例: 30=300ms)*/
    float   decel_start;      /**< [v14] 开始减速的距离阈值 (= 总行程 × DECEL_RATIO) */
} Fuzzy_PD_Controller;

/**
 * @brief 兼容旧接口的输出结构
 *
 * 本版本为单环PD，无位置外环/速度内环级联结构，
 * position_out 始终为 0.0f，speed_out 为最终 PWM 输出值。
 * 保留此结构仅为向下兼容，直接使用 speed_out 即可。
 */
typedef struct {
    float position_out;  /**< 保留字段，始终为 0.0f              */
    float speed_out;     /**< 最终PWM输出值，限幅见 FUZZY_PWM_MAX_OUT */
} Cascade_PID_Output;

/* =====================================================================
 *  公开函数接口
 * ===================================================================== */

/**
 * @brief  初始化全部 4 路模糊PD控制器
 *
 * 将 pd_L1/L2/R1/R2 的增益、误差历史、输出值全部归零，
 * 并将 Kp/Kd 设为 BASE 值，绑定对应电机引脚。
 *
 * 调用要求:
 *   必须在 Motor_Init() 和 Encoder_Init() 之后调用。
 *   整个程序生命周期只需调用一次。
 *
 * 示例:
 *   void System_Init(void)
 *   {
 *       Motor_Init();
 *       Encoder_Init();
 *       MyPWM_Init();
 *       Fuzzy_PID_Init();   // 放在硬件初始化最后
 *   }
 */
void Fuzzy_PID_Init(void);

/**
 * @brief  设置指定电机的目标位置，并消除微分冲击
 *
 * 参数:
 *   @param id          电机通道 (FUZZY_POS_PID_L1/L2/R1/R2)
 *   @param target_pos  目标脉冲数 (相对于上次 Clear_Motor_Position 的零点)
 *                      正值=正转，负值=反转，编码器轴1圈=4096脉冲
 *
 * 内部机制:
 *   将 error_last 预置为"当前误差"，使第一步 ec=0，
 *   防止目标突变时 Kd×ec 产生 PWM 突跳。
 *
 * 示例:
 *   Fuzzy_PID_Set_Target(FUZZY_POS_PID_L1, 4096);   // 编码器轴正转1圈
 *   Fuzzy_PID_Set_Target(FUZZY_POS_PID_R1, -2048);  // 反转半圈
 */
void Fuzzy_PID_Set_Target(uint8_t id, int32_t target_pos);

/* Step a single channel or all (0xff) against the last input snapshot. */
void Fuzzy_PID_Calculate(uint8_t id);

/**
 * @brief  获取指定电机上次计算的 PD 输出（不触发重新计算）
 *
 * @param id  电机通道
 * @return    Cascade_PID_Output，.speed_out 为外环输出，限幅见 FUZZY_PWM_MAX_OUT
 *            正值=正转，负值=反转
 *
 * 示例:
 *   float pwm = Fuzzy_PID_Get_Output(FUZZY_POS_PID_L1).speed_out;
 */
Cascade_PID_Output Fuzzy_PID_Get_Output(uint8_t id);

/**
 * @brief  [v11 新增] 查询指定通道外环位置环是否处于死区锁定状态
 *
 * @param id  电机通道 (FUZZY_POS_PID_L1/L2/R1/R2)
 * @return    1 = 已锁定 (位置稳定在 ±FUZZY_DB_ENTER 内,系统应禁用所有输出)
 *            0 = 正常态 (PID正常计算输出)
 *
 * 用途:
 *   级联架构下,PID.c 在外环锁定时强制把内环输出和最终 PWM 都置 0,
 *   彻底消除位置稳态偏差区间内的任何 PWM 残留。
 *
 */
uint8_t Fuzzy_PID_Is_Locked(uint8_t id);

/**
 * @brief  [v13 新增] 获取指定通道当前位置误差 (目标位置 - 实际位置)
 *
 * @param id  电机通道 (FUZZY_POS_PID_L1/L2/R1/R2)
 * @return   float 位置误差 (脉冲数), 正值=未到目标, 负值=已过目标
 */
float Fuzzy_PID_Get_Error(uint8_t id);

/**
 * @brief  [v13 新增] 强制解除指定通道的死区锁定状态 (用于级联同步停机)
 *
 * 重置 db_active 和 db_steady_count, 使该通道重新进入正常追踪模式。
 * 配合 PID.c 中的全局同步停机机制使用:
 *   未达同步条件时, 防止单通道提前锁定导致四轮不同时停止。
 *
 * @param id  电机通道 或 0xFF (全部4路)
 */
void Fuzzy_PID_Force_Unlock(uint8_t id);

void Fuzzy_PID_Sample(const uint32_t position[4]);
uint8_t Fuzzy_PID_SyncLocked(void);
int32_t Get_Motor_Position(uint8_t id);
void Clear_Motor_Position(uint8_t id);
#endif
