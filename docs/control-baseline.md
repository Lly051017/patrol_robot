# 运动控制基线及一致性报告

基线：`lly` 分支 `234f4ccebb2b225b9f41df46f51e433f6a377091`。旧文件原始字节见 [SHA-256 清单](baseline.sha256)，逐字段的原车控制值见下表。以下数值按 C 源码保留后缀和宏表达式，组内各项按列示顺序一一对应。

**结果：旧版和重构版均通过 254 项比对，差异 0。** 包括四轮重复字段、规则矩阵行、硬件通道、归档宏与 16 个函数指纹，不是 254 个独立调参项。迁移时对提取结果做了全对象严格比较；指纹去除注释及空白，统一定宽类型别名与航向只读访问器，不等于整个固件二进制一致。

迁移时使用 MSVC C11 `/O2 /fp:strict` 分别编译原版和重构版，219 行控制输出逐行一致。比对覆盖四向目标、前进与航向扰动、转向、单环变速及归零。该记录只反映给定输入的结果，不代替实车轨迹验证。

约定：下文“步”指控制任务一次调用（原相对延时 10 ms，并非固定间隔保证），“窗”指 50 ms 编码器采样。P 为脉冲，V 为 P/窗，U 为位置环内部输出，H 为航向控制内部输出，PWM 为驱动占空比计数。增益按原离散实现表示，不折算成连续时间 SI 参数。旧控制目录 `adapt/Control/`，新控制目录 `algorithm/control/`。

## 节拍、校准与积分

旧 `adapt/Hardware/Timer.c`、`application/App_FreeRTOS.c`、旧控制目录 `IMU660RB.c` → `config/control_config.h`、`adapt/IMU/imu_driver.c`、`algorithm/estimation/attitude.c` 和新控制目录 `IMU660RB.c`。按行区分上电、PIT 与控制步。

| 名称 | 旧值 = 新值 | 含义与单位 |
|---|---|---|
| `ENCODER_WINDOW_MS` / `CONTROL_DELAY_MS` | `50` / `10` | PIT 编码器与 IMU 采样周期 / 控制任务相对延时（ms） |
| `IMU_SETTLE_MS` / `CALIB_SAMPLES` / `IMU_CALIB_MS` | `200` / `100` / `10` | 上电静置（ms）/ Z 轴平均次数 / 每次等待（ms） |
| `GYRO_DT` / `HEADING_DT` | `0.05f` / `0.01f` | 每窗陀螺积分步长 / 每步航向积分步长（s） |
| `GYRO_INTEGRATION` / `HEADING_REFERENCE` | `gyro_z*GYRO_DT` / `g_gyro_z_offset` | 每窗角度增量（°）/ 锁定时参考值来源（见下） |

**保留原行为，不按旧注释修正。** 10 ms 控制步可重复消费相同 50 ms 测速值。陀螺积分没有减掉静止均值；`Heading_Lock` 把 °/s 的零偏数值直接赋给角度参考，而不是捕获当前角。改变这些行为将影响微分、积分、稳态偏差和实车调参。若另立项目调整，须先获授权，再以同一批传感器数据对比并在台架复测漂移、阶跃和停机。

## 两套速度环（每控制步）

旧 → 新控制目录 `Speed_PID.c`（单环 `Speed_PID_*`）和 `PID.c`（级联内环 `cas_spid_*`）。各组 L1、L2、R1、R2 逐项相同，合并显示；不是两套通用参数互相替换。

| 字段 | 单环：前 = 后 | 级联：前 = 后 | 含义与单位 |
|---|---|---|---|
| `Kp` | `2.0f` | `2.0f` | 误差一阶差分系数，PWM/V |
| `Ki` | `0.2f` | `0.05f` | 当前速度误差增量系数，PWM/V |
| `Kd` | `2.0f` | `1.5f` | 测速二阶差分系数，PWM/V |
| `target_speed` | `0.0f` | `0.0f` | 目标初值，V |
| `Pwm_Max_Out` | `8000` | `8000.0f` | 输出幅值上限，PWM |
| `integral_sum` | `0.0f` | `0.0f` | 历史积分字段初值，离散误差累加 |
| `integral_limit` | `10000.0f` | `10000.0f` | 历史积分字段上限，不是增量式实际输出限幅 |
| `output_dead_zone` | `0.0f` | `0.0f` | 输出死区，PWM |
| `actual_speed_filt` | `0.0f` | `0.0f` | 滤波测速初值，V |
| `actual_speed_filt_last` | `0.0f` | `0.0f` | 上一步滤波测速，V |
| `actual_speed_filt_p2` | `0.0f` | `0.0f` | 前两步滤波测速，V |
| `first_cycle` | `1` | `1` | 首周期标志，布尔 |
| `zero_target_count` | `0` | `0` | 连续零目标计数初值，步 |
| `output_decay_rate` | `80.0f` | `80.0f` | 静默衰减量，PWM/步 |
| `zero_target_threshold` | `0.15f` | `0.15f` | 零目标阈值，V |

## 速度滤波与级联

旧 → 新控制目录 `Speed_PID.c`、`PID.c`、`PID.h`。每控制步，顺序 L1、L2、R1、R2。

| 名称 | 旧值 = 新值 | 含义与单位 |
|---|---|---|
| `SPEED_FILTER` | `0.7f*pid->actual_speed_filt+0.3f*pid->Actual_speed` | 测速一阶滤波，V |
| `SPEED_ZERO_SAMPLES` / `SPEED_STILL_BAND` | `3` / `2.0f` | 静默判定连续步数 / 实测速度容忍带半宽，V |
| `CASCADE_SPEED_SCALE` | `0.3f` | 外环至内环比例，V/U |
| `CASCADE_CH_L1` / `CASCADE_CH_L2` / `CASCADE_CH_R1` / `CASCADE_CH_R2` | `FUZZY_POS_PID_L1` / `FUZZY_POS_PID_L2` / `FUZZY_POS_PID_R1` / `FUZZY_POS_PID_R2` | 内环到位置环的通道别名，无量纲 |

## 模糊位置环

旧 → 新控制目录 `Fuzzy_Pid.h`、`Fuzzy_Pid.c`。位置模式每控制步；分辨率仅作硬件说明。

| 名称 | 旧值 = 新值 | 含义与单位 |
|---|---|---|
| `FUZZY_POS_PID_L1` / `FUZZY_POS_PID_L2` / `FUZZY_POS_PID_R1` / `FUZZY_POS_PID_R2` | `0u` / `1u` / `2u` / `3u` | 轮通道索引 |
| `ENCODER_RESOLUTION` / `PULSE_PER_REV` | `1024u` / `(ENCODER_RESOLUTION*4u)` | 编码器分辨率及四倍频计数/编码器转，非已知车轮转数关系 |
| `FUZZY_SET_SIZE` | `7u` | 模糊等级数 |
| `FUZZY_E_SCALE` / `FUZZY_EC_SCALE` | `833.3f` / `33.3f` | 误差量化尺度（P）/ 变化量尺度（P/步） |
| `FUZZY_KP_BASE` / `FUZZY_KD_BASE` | `2.0f` / `0.3f` | 初始比例 / 差分增益，U/P、U/(P/步) |
| `FUZZY_KP_MIN` / `FUZZY_KP_MAX` | `0.05f` / `5.0f` | 比例增益下限 / 上限，U/P |
| `FUZZY_KD_MIN` / `FUZZY_KD_MAX` | `0.05f` / `1.5f` | 差分增益下限 / 上限，U/(P/步) |
| `FUZZY_KI` / `FUZZY_I_RANGE` / `FUZZY_I_OUT_MAX` | `0.010f` / `300.0f` / `400.0f` | 积分增益（U/累计P）/ 激活范围（P）/ 积分贡献上限（U） |
| `FUZZY_DB_ENTER` / `FUZZY_DB_EXIT` / `FUZZY_DB_HOLD_CYCLES` | `40` / `80` / `5` | 进入 / 退出死区（P）及连续确认步数 |
| `FUZZY_SOFT_START_CYCLES` / `FUZZY_DEADBAND_PULSE` | `25` / `FUZZY_DB_ENTER` | 保留软启动宏（步）/ 死区别名（P），不据宏名新增逻辑 |
| `FUZZY_PWM_SLEW_MAX` | `500.0f` | 每步输出变化上限，U/步 |
| `FUZZY_DECEL_RATIO` / `FUZZY_DECEL_MIN_PWM` / `FUZZY_DECEL_MIN_ZONE` | `0.25f` / `300.0f` / `80.0f` | 减速区占比 / 减速限幅下界（U）/ 最小区宽（P） |
| `FUZZY_EC_FILTER_ALPHA` | `0.5f` | 误差差分滤波历史权重，无量纲 |
| `FUZZY_FRICTION_FF` / `FUZZY_E_FF_FULL` | `200` / `40.0f` | 摩擦前馈幅值（U）/ 全量误差（P） |
| `FUZZY_PWM_MAX_OUT` | `1600.0f` | 外环输出上限（U），不等于电机 PWM 上限 |
| `FUZZY_SYNC_STOP_ENABLE` / `FUZZY_SYNC_STOP_DELAY` | `1` / `5` | 同步停机开关 / 延迟（步） |
| `LOCK_INTEGRAL_DECAY` | `0.95f` | 锁定时积分保留比例，无量纲 |

规则矩阵（`Fuzzy_Pid.c`），误差 e 为行，变化量 ec 为列，均按 NB → PB 排列。每步查表，值为无量纲等级。

| 行索引 | Kp_Rule 前 = 后 | Kd_Rule 前 = 后 |
|---|---|---|
| 0 | 6,6,5,5,4,3,2 | 5,4,3,1,3,4,5 |
| 1 | 5,5,5,4,3,3,2 | 5,4,3,1,3,4,5 |
| 2 | 4,4,3,3,2,2,1 | 5,5,4,2,4,5,5 |
| 3 | 1,1,0,0,0,1,1 | 6,5,4,1,4,5,6 |
| 4 | 1,2,2,3,3,4,4 | 5,5,4,2,4,5,5 |
| 5 | 2,3,3,4,5,5,5 | 5,4,3,1,3,4,5 |
| 6 | 2,3,4,5,5,6,6 | 5,4,3,1,3,4,5 |

## 航向保持与旋转

旧控制目录 `IMU660RB.c` → `config/control_config.h` 与新控制目录 `IMU660RB.c`。每控制步。

| 名称 | 旧值 = 新值 | 含义与单位 |
|---|---|---|
| `HEADING_KP_FAST` / `HEADING_KP_SLOW` | `14.0f` / `5.0f` | 快 / 慢区比例增益，H/° |
| `HEADING_KD_FAST` / `HEADING_KD_SLOW` | `18.0f` / `8.0f` | 快 / 慢区测量差分增益，H/(°/步) |
| `HEADING_KI` / `HEADING_KB` | `0.4f` / `1.0f` | 积分增益 H/(°·s) / 反算抗饱和系数 |
| `HEADING_DEADBAND` | `0.5f` | 航向死区半宽，° |
| `HEADING_OUTPUT_MAX` / `HEADING_OUTPUT_RATE_MAX` | `800.0f` / `200.0f` | 最大输出 H / 最大变化 H/步 |
| `HEADING_INTEGRAL_LIMIT` / `HEADING_INTEGRAL_SEP` | `300.0f` / `15.0f` | 积分状态上限（°·s）/ 积分分离阈值（°） |
| `HEADING_D_FILTER_ALPHA` | `0.75f` | 测量微分新样本权重，无量纲 |
| `HEADING_SETTLE_ENTER` / `HEADING_SETTLE_EXIT` | `2.0f` / `6.0f` | 变增益过渡区两界，° |
| `YAW_SPEED_SCALE` / `YAW_PWM_SCALE` | `0.7f` / `5.0f` | 轮速差偏移 V/H / 旧 PWM 比例（保留宏，不参与速度环） |
| `ROTATE_DONE_DEADBAND` / `ROTATE_DONE_CYCLES` | `1.5f` / `15` | 转向到位带（°）/ 连续确认步数 |
| `YAW_DECAY` / `YAW_ZERO` / `YAW_ACCEL` | `0.1f` / `5.0f` / `1.0f+0.3f*(1.0f-blend)` | 死区输出保留比例 / 归零阈值 H / 积分加速倍率 |

## 板级映射

前后均在 `adapt/Motion/Motor.h`、`adapt/Hardware/PWM.h`、`PWM.c`、`Encoder.c`。引脚和载波在启动时配置，编码器每窗读取，PWM 由控制步写入或急停清零。

| 名称 | 旧值 = 新值 | 含义与单位 |
|---|---|---|
| `MOTOR_L1_DIR` / `PWM_CH1_L1` | `C9` / `(PWM2_MODULE1_CHA_C8)` | 方向 GPIO / PWM 通道 |
| `PWM.PWM_CH1_L1` | `17000,0` | 载波 Hz、初始占空比计数 |
| `Encoder.L1` | `encoder_get_count(QTIMER1_ENCODER2)` | 读取通道与符号，P/窗 |
| `QTIMER1_ENCODER2` | `QTIMER1_ENCODER2_CH1_C2,QTIMER1_ENCODER2_CH2_C24` | 编码器 A、B 相引脚 |
| `MOTOR_L2_DIR` / `PWM_CH3_L2` | `D2` / `(PWM2_MODULE3_CHB_D3)` | 方向 GPIO / PWM 通道 |
| `PWM.PWM_CH3_L2` | `17000,0` | 载波 Hz、初始占空比计数 |
| `Encoder.L2` | `encoder_get_count(QTIMER2_ENCODER1)` | 读取通道与符号，P/窗 |
| `QTIMER2_ENCODER1` | `QTIMER2_ENCODER1_CH1_C3,QTIMER2_ENCODER1_CH2_C4` | 编码器 A、B 相引脚 |
| `MOTOR_R1_DIR` / `PWM_CH2_R1` | `C7` / `(PWM2_MODULE0_CHA_C6)` | 方向 GPIO / PWM 通道 |
| `PWM.PWM_CH2_R1` | `17000,0` | 载波 Hz、初始占空比计数 |
| `Encoder.R1` | `-encoder_get_count(QTIMER1_ENCODER1)` | 读取通道与符号，P/窗 |
| `QTIMER1_ENCODER1` | `QTIMER1_ENCODER1_CH1_C0,QTIMER1_ENCODER1_CH2_C1` | 编码器 A、B 相引脚 |
| `MOTOR_R2_DIR` / `PWM_CH4_R2` | `C10` / `(PWM2_MODULE2_CHB_C11)` | 方向 GPIO / PWM 通道 |
| `PWM.PWM_CH4_R2` | `17000,0` | 载波 Hz、初始占空比计数 |
| `Encoder.R2` | `-encoder_get_count(QTIMER2_ENCODER2)` | 读取通道与符号，P/窗 |
| `QTIMER2_ENCODER2` | `QTIMER2_ENCODER2_CH1_C5,QTIMER2_ENCODER2_CH2_C25` | 编码器 A、B 相引脚 |

## 历史直行试验（不参与固件）

旧 `adapt/Motion/Straight_Drive.h` → `docs/legacy/Straight_Drive.h.txt`。原为 `#if 0`，按历史 10 ms 设计步说明，无实际执行周期。

| 名称 | 旧值 = 新值 | 含义与单位 |
|---|---|---|
| `FWD_KP` / `FWD_KD` / `FWD_KI` | `0.15f` / `0.50f` / `0.003f` | 前向比例、差分、积分离散增益，脉冲误差到目标速度 |
| `FWD_VY_MAX` / `FWD_VY_MIN` | `250.0f` / `8.0f` | 前向速度上限 / 下限，V |
| `FWD_I_RANGE` / `FWD_DONE_COUNTS` | `300` / `25` | 积分范围及到位死区，P |
| `LAT_KP` / `LAT_KI` | `0.35f` / `0.012f` | 侧向比例和积分离散增益，脉冲误差到速度 |
| `LAT_VX_MAX` / `LAT_I_LIMIT` | `80.0f` / `200.0f` | 侧向速度上限（V）/ 积分累加限幅 |
| `STRAIGHT_DONE_HOLD_CYCLES` | `5` | 到位确认步数 |

## 函数指纹

以下均已通过旧源和新源双向检查。

- `Fuzzy_Pid.c`：`fuzzify`、`fuzzy_adjust_gains`、`pd_step`、`fuzzy_update_sync_stop_state`
- `PID.c`：`cascade_step`、`reset_inner_pid`、`Cascade_PID_Set_Target`
- `IMU660RB.c`：`Heading_Rotate`、`Heading_Update`、`Heading_Lock`、`Heading_Unlock`、`heading_pid_calculate`、`heading_pid_reset`
- `Speed_PID.c`：`Speed_PID_Calculate`
- `adapt/Motion/Motor.c → chassis/pulse_motion.c`：`Mecanum_Move`
- `adapt/Motion/Motor.c`：`Motor_Set`
