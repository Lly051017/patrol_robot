# 底盘接入、标定及实车验收

## 接入边界

上层只包含 [Chassis API](../interface/chassis/chassis.h)（`chassis.h`），从普通 FreeRTOS 任务调用。实时控制任务是唯一常规输出者。禁止从 ISR 调用、并发写 PID 或直接调用 `adapt/` 或 `algorithm/` 的内部实现。启动代码负责一次性 `Chassis_Init(&cal)`，上层不要再次初始化。原车控制参数已生效，`calibrated` 只表示毫米制运动模型可用，不代表 PID 是否有效。上电初始化后由控制任务发布就绪，在 `CHASSIS_STARTING` 期间不接收运动。

- 车头 +X，左侧 +Y，逆时针 +Z。距离 mm，线速度 mm/s，`wz` 为 rad/s，其他角度为度。方向角从车头逆时针计。轮序 `L1, L2, R1, R2` = 左前、左后、右前、右后。
- 一次调用只提交，返回 `CHASSIS_OK` 表示受理，不表示动作完成。仅保留最新待执行运动，新的离散指令和速度指令相互替代。连续速度刷新不重置速度 PID；切换模式重置历史。多个上层来源应先在应用侧仲裁。
- `Chassis_GetFeedback()` 返回同一控制步发布的快照；`command_id` 为最近开始处理的指令编号（接收序号，允许跳号、回绕），不提供完成事件历史。`Chassis_GetState()` 只取其中的状态。停止优先于未消费指令，未开始的指令可能从未出现在反馈中。
- `wheel_delta` 始终为最近一个 50 ms 窗口的带符号脉冲，非 10 ms 增量。仅 `velocity_valid` 时读取 `wheel_mm_s` 及 `measured`；`measured.wz` 来自轮速反解，不是陀螺仪。仅 `imu_valid` 时读取 `yaw_deg`（−180° 至 +180°）。`hold_active` 不含主动旋转。IMU 标志反映初始化与校准结果，不是在线断线诊断。

| 接口 | 行为 |
|---|---|
| `Chassis_MovePulses(forward,left)` | 直接提交前向和左向相对脉冲，负数表示相反方向。使用原级联 PID，无需机械换算。两轴均为零等价于停止。默认航向保持需要 IMU，超时 30 s。 |
| `Chassis_SetVelocity(vx,vy,wz)` | 连续车体系速度，按最大轮速等比缩放；全零相当于 `Stop`。自提交起 250 ms 未刷新则锁存超时。 |
| `Chassis_MoveVector(speed,direction_deg)` | 等价于 `(speed*cosθ, speed*sinθ, 0)`，也要持续刷新。 |
| `Chassis_MoveRelative(x_mm,y_mm)` | 将两轴位移四舍五入到脉冲，按四轮目标进入原位置/速度级联；四轮均锁定才完成。不是世界坐标路径跟踪。 |
| `Chassis_Rotate(angle_deg)` | 相对原地旋转，接受 ±180° 以内；更大角度需上层分段并逐段确认。180° 等距情形沿用原环绕规则。 |
| `Chassis_SetHeading(yaw_deg)` | 绝对航向折算为最短角差，反号后交给原顺时针为正的旋转接口。位移和转向均限时 30 s。 |
| `Chassis_EnableHeadingHold(enable)` | 默认开启。非零 `wz` 暂停航向修正，回到平移后按设置恢复；原地旋转独占航向环。保留原锁定参考值行为，并非新增的任意当前角捕获。 |
| `Chassis_Stop()` | 普通停止；丢弃待执行运动，控制任务置零 PWM、复位状态，反馈 `ABORTED`。不会清除已有故障。 |
| `Chassis_EmergencyStop()` | 更高优先级独立锁存，调用时直接置零四轮 PWM，控制任务下一步复位控制器并发布 `FAULT / ESTOP`。这是软件请求，不是硬件断电；任务失调时不保证停机延迟。 |
| `Chassis_ClearFault()` | 确认原因消失后调用；等待新快照回到 `IDLE` 才能发新命令。不会自动重放。致命 RTOS 失败只能复位。 |

未初始化或未就绪、非法浮点/越界、未标定、无可用 IMU、队列创建失败、停机待处理、故障锁存分别返回 `CHASSIS_NOT_READY`、`BAD_ARGUMENT`、`UNCALIBRATED`、`NO_IMU`、`NO_MEMORY`、`STOP_PENDING`、`FAULT_LATCHED`（后续名称均省略 `CHASSIS_`）。受理失败不会隐式取消上一条有效命令。超时为 `FAULT / CHASSIS_TIMEOUT`。不依赖 IMU 的开环角速度命令仍允许执行；无 IMU 时纯平移需先显式关闭保持。

## 示例（互相独立，不加入固件启动链）

示例不参与固件启动。下方脉冲接口可直接使用；毫米制速度接口需先配置机械参数。

```c
#include "chassis.h"

/* 由上层在明确授权且确认标定后周期调用，例如每 50 ms；释放使能即停止。 */
ChassisResult manual_step(bool enabled, float forward, float left, float ccw)
{
    if (!enabled) return Chassis_Stop();
    return Chassis_SetVelocity(forward, left, ccw);
}

/* 仅在按钮上升沿调用一次；禁止每个控制步重发位置命令。 */
ChassisResult request_displacement(int32_t forward_pulses, int32_t left_pulses)
{
    return Chassis_MovePulses(forward_pulses, left_pulses);
}
```

例如 `Chassis_MoveVector(speed, 30.0f)` 以车头左偏 30° 平移；`Chassis_Rotate(90.0f)` 逆时针相对转向；`Chassis_SetHeading(0.0f)` 指向初始化角。上层提交离散命令前记录旧 `command_id`，在后续周期以不同编号识别新动作，处理 `RUNNING / COMPLETED / ABORTED / FAULT`。另设应用截止时间；禁止无限等待或基于旧的 `COMPLETED` 直接开始下一个动作。

## 标定：不要猜测底盘尺寸

编辑 `config/chassis_config.h` 的 `CHASSIS_CALIBRATION`，构建后生效。保持 `verified=false` 直至逐项核实。

1. 实测前后轮轴中心距 `wheelbase_mm` 和左右轮中心距 `track_mm`，均为全距，不是半距。
2. 优先用多圈或长距离直线实测 `pulses_per_mm = |累计脉冲| / 实际滚动距离mm`，分别核对四轮和两个方向。当前模型使用一套共同尺度，差异大时先排查机械和安装问题。
3. 或填 `pulses_per_mm=0`，给出有效滚动直径 `diameter_mm` 和 `pulses_per_wheel_rev`。若编码器在电机端，每轮脉冲 = 编码器每转有效计数 × 每轮一圈电机转数。1024×4 是编码器计数，不自动等于车轮计数；不要对已换算的数据重复倍频。旧资料中“约 50 mm”不能充当实测值。
4. `max_wheel_mm_s` 来自独立台架实测允许轮速。每窗脉冲上限须为正、有限且 ≤32767。该值只约束新增速度模式；位置/角度模式仍使用冻结的旧限幅。所有字段确认后显式设置 `verified=true`。该配置不限制原生脉冲位移、相对转角或绝对航向。
5. UART4 仅作通用收发，115200、TX C16、RX C17。WiFi TCP 地址在 `config/board_config.h`，端口沿用逐飞配置。避免将实际凭据写入日志或报告。调试观察 `APP_GetDiagnostics()` 的任务周期（tick）、两任务历史最小空闲栈（字）、最小剩余堆（字节）、日志丢弃数；在遥测任务第一次采样前资源字段不可作为结论。

## 待实车验证（本次未烧录）

- [ ] 断开动力或架空固定，准备独立物理断电。未标定上电及无 WiFi 时确认四路 PWM 均为零，毫米位移和非零速度请求返回未标定，控制任务继续运行。
- [ ] 手动转轮确认 `L1/L2/R1/R2` 通道、极性、每圈脉冲和 50 ms 更新；静止校准、手动左右转向核实陀螺仪符号、漂移及跨零。
- [ ] 标定后在架空状态以台架允许的低速逐项确认四个轴向、斜向、正反转、叠加转向以及从位置锁定切换到速度模式。先验证停止、急停、清故障不重启和心跳丢失，再考虑落地。
- [ ] 空旷场地复测原四向位移、到位判定、旋转保持、任意角度及复合速度；与实车历史基线对比误差、振荡、漂移。未获授权不调整冻结常数。
- [ ] 在 WiFi 连接、重试、队列溢出和持续运动中记录 B9 周期与最大抖动、250 ms/30 s 超时后的实际停机延迟、任务栈高水位及剩余堆。软件超时受调度延迟影响，不承诺硬实时上界。
