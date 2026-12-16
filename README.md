# Crazy-Car V2.0 · RT1064 全向底盘

**上电保持静止，等待上层任务明确提交命令。** 工程直接使用原车速度、模糊位置、级联和航向 PID 及其限幅，不需重新输入控制参数。未添加 UART 控车协议。

- 原车脉冲位移：`Chassis_MovePulses(forward, left)`。参数是相对编码器脉冲，正值分别指向车头、车左，不是毫米。
- 角度控制：`Chassis_Rotate(angle_deg)` 和 `Chassis_SetHeading(yaw_deg)` 使用 IMU，逆时针为正。默认开启的平移航向保持也需要 IMU。
- 毫米位移和速度：`Chassis_MoveRelative`、`Chassis_SetVelocity`、`Chassis_MoveVector` 需要[机械参数](config/chassis_config.h)。当前几何和轮速数据为零，不进行无效换算，非零速度及毫米位移请求返回 `CHASSIS_UNCALIBRATED`。

使用 IAR Embedded Workbench 9.2 打开 [iar/rt1064.eww](iar/rt1064.eww)，选择 `nor_sdram_zf_dtcm` → Rebuild All。工程使用仓库内 `libraries/`。也可在根目录用 PowerShell 全量编译（不烧录）：

```powershell
& 'C:\Program Files\IAR Systems\Embedded Workbench 9.2\common\bin\IarBuild.exe' .\iar\program\rt1064.ewp -build nor_sdram_zf_dtcm -parallel 8 -log warnings
```

- 接入：[Chassis API 与标定说明](docs/chassis.md) · [头文件](interface/chassis/chassis.h) · [日志开关](config/debug_config.h)
- 审查：[架构与验收报告](docs/architecture.md) · [原车控制参数](docs/control-baseline.md) · [文件清单](docs/changes.md)

## 代码分层

`app` 只调用 `interface`。接口分别调用 `adapt`（外设和麦克纳姆驱动）与 `algorithm/control`（仅 PID）。上位机交互代码放在 `app/`；底盘控制使用 `interface/chassis/chassis.h`，运行日志使用 `interface/log/logger.h`，UART/TCP 读写与原有帧处理分别使用 `interface/protocol/host_io.h` 和 `interface/protocol/host_frames.h`。`user/` 内容不改：`user/src/main.c` 是唯一启动入口，IAR 继续编译原中断代码。分层规则及构建验收见[架构说明](docs/architecture.md)。

## WiFi 运行日志

在 [debug_config.h](config/debug_config.h) 搜索 **`<<< 在此修改当前调试模式 >>>`**，只改下面这一行，重新编译即可。不要同时定义多个 `DEBUG_MODE`。

```c
#define DEBUG_MODE          DEBUG_MODE_WIFI
```

| 可选值 | 接收方式 |
|---|---|
| `DEBUG_MODE_WIFI`（默认） | 在 [board_config.h](config/board_config.h) 确认电脑 IP，先用原调试工具在 TCP Server 端口 8086 监听，再给底盘上电。无需发指令。 |
| `DEBUG_MODE_SERIAL` | 用 UART1，115200 波特率。启动记录在首次入网前输出，可用于排查热点或 TCP 连接失败。 |
| `DEBUG_MODE_OFF` | 编译关闭运行日志，不创建日志队列。原 WiFi 任务及其通信初始化仍保留。 |

`LOG_LEVEL` 取 `LOG_LEVEL_ERROR`、`LOG_LEVEL_WARN`、`LOG_LEVEL_INFO`、`LOG_LEVEL_DEBUG`（默认）。所选等级及更严重的消息才会输出。`LOG_BOOT_ENABLE`、`LOG_WIFI_ENABLE`、`LOG_MOTION_ENABLE`、`LOG_IMU_ENABLE`、`LOG_ENCODER_ENABLE`、`LOG_RTOS_ENABLE` 分别控制对应类别，`0` 关闭、`1` 开启。关闭 WiFi **日志类别**不更换输出通道。

### 如何调用

```c
#include "logger.h"

/* 普通任务，日志队列初始化之后。无需自行添加换行。 */
LOG_I("Boot", "System initialized");
LOG_W("WiFi", "Connection failed");
LOG_E("Motion", "Emergency stop");
LOG_D("Drive", "id=%lu", (unsigned long)id);
```

`DEBUG_PRINTF()` 和 `wifi_printf()` 按 DEBUG 级别走同一通道。普通任务在调用栈上格式化后零等待投递，不能在中断或 `Motor_Task` 中使用；控制任务只提交[结构化事件](adapt/Motion/drive_events.h)。初始化阶段使用 `LOG_BOOT("literal")`，只传静态字符串，不传临时缓冲区或格式参数。不要记录密码等敏感信息。

### 如何读日志

每行格式为 `[标签] t=毫秒 level=等级 内容`，英文 ASCII、CRLF 结尾。`t` 是事件发生时的 RTOS tick（本工程 1 ms/tick，启动缓存为 0），不是电脑接收时间。文本与事件分队列，跨队列以 `t` 和 `id` 关联。以下为格式示例，并非实车数据：

```text
[Motion] t=3200 level=INFO id=1 POSITION START
[Target] t=3200 level=INFO id=1 forward=4800 left=0
[Target] t=3200 level=INFO id=1 wheel=4800,4800,4800,4800
[Motion] t=4800 level=INFO id=1 session=1 POSITION COMPLETED elapsed=1600ms error=OK
```

| 标签 | 含义 |
|---|---|
| Boot / WiFi | 初始化调用、任务和调度器启动、入网与 TCP 尝试次数。`setup done` 仅说明调用返回。`metric=0` 表示机械参数未标定。 |
| Motion / Target | `START` 是实际执行，不是受理。`session` 为连续速度流首条编号，刷新只更新 `id` 和周期目标。`COMPLETED` 完成，`ABORTED` 被停止或替代，`CANCELLED before start` 为尚未执行就被停止。`FAULT` 如 `ESTOP`、`TIMEOUT` 需显式清除，清除后 `IDLE`，不会重放旧指令。 |
| Reject | 按 `DEBUG_MOTION_MS` 汇总新拒绝数量、最后一次模式和原因，如 `UNCALIBRATED`、`NO_IMU`、`STOP_PENDING`、`FAULT_LATCHED`。不是当前动作的执行结果。 |
| Drive / Encoder / IMU | 运动中默认每 500 ms 输出耗时、保持状态、最近 50 ms 的四轮脉冲（L1、L2、R1、R2）、航向（度，逆时针为正）。`measured` 只在标定及换算有效时输出，`vx/vy` 为 mm/s，`wz` 为 rad/s。 |
| Status / RTOS | `DEBUG_HEALTH_MS` 默认 5000 ms。状态、控制次数、最近/最大周期（tick）、电机和 WiFi 任务栈高水位（剩余字数）、当前/最小堆（B）、两队列排空前使用量、`drops`、`trunc`、`tx_fail` 累计值。 |

启动缓存 24 项，运动事件与文本队列各 16 项。每行最多 127 字节（含 CRLF），超长消息分行，后续行带 `part=`。单次格式化缓冲区 384 字节，超出时标记 `[truncated]` 并计数。离线时仅有限缓存，队满丢弃新记录，不阻塞控制。`tx_fail` 表示本地发送失败，不代表对端已收或丢包；维持原 TCP 透传策略，不加心跳、应答、强制重连或串口回退。栈溢出和内存失败钩子优先停机，只能通过调试器查看 `diagnostics.failure`。
