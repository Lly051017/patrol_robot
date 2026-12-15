#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H
/* Frozen controller and acquisition time bases (different by design here). */
#define CONTROL_DELAY_MS 10
#define ENCODER_WINDOW_MS 50
#define HEADING_KP_FAST             14.0f   /**< 快速响应区Kp: 8→14, 大幅提升大误差响应, 配合更强D阻尼防超调 */
#define HEADING_KP_SLOW             5.0f    /**< 平稳收敛区Kp: 2.5→5, 提高小误差推力, 缩短尾段收敛时间 */
#define HEADING_KI                  0.4f    /**< 积分增益: 0.15→0.4, 加速消除静差, 配合放宽分离阈值 */
#define HEADING_KD_FAST             18.0f   /**< 快速响应区Kd: 12→18, 同步增大保持阻尼比, 防Kp提升后超调 */
#define HEADING_KD_SLOW             8.0f    /**< 平稳收敛区Kd: 5→8, 强化近零点阻尼防稳态振荡    */
#define HEADING_KB                  1.0f    /**< 反算抗饱和增益: 标准值                          */
#define HEADING_DEADBAND            0.5f    /**< 航向死区(°): 1.0→0.5, 提高稳态精度, 死区内硬归零消除残余振荡 */
#define HEADING_OUTPUT_MAX          800.0f  /**< 航向PID最大输出: 保持800                        */
#define HEADING_OUTPUT_RATE_MAX     200.0f  /**< 输出变化率限幅: 100→200, 放开限制让大误差时PID能快速堆出力 */
#define HEADING_INTEGRAL_LIMIT      300.0f  /**< 积分上限: 150→300, 配合提高Ki和放宽分离阈值, 防积分项被截顶 */
#define HEADING_INTEGRAL_SEP        15.0f   /**< 积分分离阈值(°): 3→15, ★核心修改★ 放开大误差时的积分工作 */
#define HEADING_D_FILTER_ALPHA      0.75f   /**< 微分滤波系数: 0.80→0.75, 略降滤波保留D响应速度  */
#define HEADING_SETTLE_ENTER        2.0f    /**< 变增益快速区下界(°): 5→2, 让快速区Kp更早起作用 */
#define HEADING_SETTLE_EXIT         6.0f    /**< 变增益快速区上界(°): 10→6, 缩短过渡区, 5°+误差直接用大Kp */
#define HEADING_DT                  0.01f   /**< 控制周期(s), 10ms                              */
#define CALIB_SAMPLES               100     /**< 陀螺零偏校准采样次数(100 次≈1秒)           */
#define GYRO_DT                     0.05f   /**< 陀螺积分步长(秒), 匹配 50ms 采集数据周期    */
#define YAW_SPEED_SCALE         0.7f    /**< omega→速度环偏移: 0.35→0.7, ★核心修改★ 修正力度翻倍 */
#define YAW_PWM_SCALE           5.0f    /**< omega(脉冲/周期) → PWM修正转换系数 (保留, 速度环模式不使用) */

#define ROTATE_DONE_DEADBAND    1.5f    /**< 旋转到位误差死区(°): |目标航向-当前航向|<此值视为接近到位 */
#define ROTATE_DONE_CYCLES      15      /**< 到位稳定判定周期数(Heading_Update调用周期), 防止穿越误判 */

#endif
