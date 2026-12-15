# Crazy-Car V2.0 架构与软件验收

2026-12-15 · RT1064 / FreeRTOS · 基线 `234f4ccebb2b225b9f41df46f51e433f6a377091`（`lly`）。开始时已有未跟踪的升级方案及已删除的竞赛测试文件，均未改动。参见[变更清单](changes.md)、[参数比对](control-baseline.md)和[实车验收清单](chassis.md)。

**原车 PID 和控制参数直接使用。** 系统就绪后可提交脉冲位移及 IMU 转向，不自动运动。机械参数为零时禁用毫米位移、非零物理速度和物理速度反馈。未烧录或驱动实车。

## 旧版与新版

| 方面 | 旧版 | V2.0 |
|---|---|---|
| 工程边界 | IAR 部分输入指向仓库外的逐飞库；通用头包含应用接口 | 工程相对路径只指向仓库内；显式包含所需头文件 |
| 业务 | SBF、竞赛执行及视觉地图与驱动同工程；启动任务初始化地图，不代表所有竞赛分支都在运行 | 移除竞赛代码和工程引用，旧说明仅归档；UART4 只保留通用收发和 FIFO |
| 应用 | 临时 Start_Task → Motor_Task、Wifi_Task；Speed_Task 创建已注释 | 调度器启动前直接创建两个应用任务，控制和通信分开，资源故障停机 |
| 运动 | 轮目标、航向联动、桥臂输出混在电机接口；位置为脉冲 | 单一非阻塞 C API，速度/相对位移/转角/绝对航向，命令时效和反馈快照 |
| 控制 | 控制器跨文件引用传感器和输出；位置清零与中断累加共享状态 | 四轮帧、位置软件零点、独立 IMU 采集与积分、控制任务持有 PID；原公式、限幅和节拍冻结 |
| 诊断 | 调试分支和通信耦合，失败路径不完整 | 低优先级初始化及异步日志；控制周期、栈、堆和丢包统计；内存及栈钩子 |

设计参考（GitHub 项目与采用范围）：`wpilibsuite/allwpilib` 的车体/轮速模型与等比限速、`ros-controls/ros2_controllers` 的 mecanum 命令与反馈分离、RoboMaster Development Board C Examples 的板级分层、`PX4/PX4-Autopilot` 的模块边界、`FreeRTOS/FreeRTOS-Kernel` 的队列与任务接口。未引入这些项目的新框架、外部构建依赖或移植上游控制器；实际符号、坐标、参数以本仓库原车实现为准。保留原工程及依赖的许可声明。

## 模块依赖（调用方向）

```mermaid
flowchart TD
    Main[user/src/main.c] --> App[application / App_FreeRTOS]
    Main --> Board[adapt / 板级初始化]
    User[上层任务] --> C[chassis / Chassis API 与状态机]
    App --> C
    App --> Comm[adapt / Communication]
    C -->|仅事件| Logger[adapt / Communication / logger]
    Comm --> Logger
    Logger -->|周期快照| C
    C --> K[algorithm / kinematics 标准 C]
    C --> Pulse[chassis / 内部脉冲适配]
    Pulse --> PID[algorithm / control]
    C --> PID
    C --> Motor[adapt / Motion 电机输出]
    C --> Sensors[adapt / Hardware 编码器及 IMU 驱动]
    Sensors --> Est[algorithm / estimation]
    PID --> Est
    C --> Conf[config / 标定与时限]
    PID --> Frozen[config / 时基与控制参数]
    Est --> Frozen
    Comm --> Lib[libraries / 逐飞及 NXP SDK]
    Motor --> Lib
    Sensors --> Lib
    App --> RTOS[libraries / FreeRTOS]
    C --> RTOS
    Pulse --> RTOS
```

- `Mecanum_BuildModel` 校验几何和尺度；正逆运动学及归一化不包含硬件或 RTOS 头。`K=(轴距+轮距)/2`，四轮顺序为左前、左后、右前、右后。轮目标为 `x-y-Kw, x+y-Kw, x+y+Kw, x-y+Kw`。正解使用四轮和、横移差及左右差分别除以 `4, 4, 4K`。速度经 `脉冲/mm × 0.05 s` 进入单环，叠加航向差速后再按同一比例限幅。
- `Chassis_MovePulses` 直接使用两轴脉冲，`Chassis_MoveRelative` 先将毫米换算为脉冲，二者均传入旧 `Mecanum_Move(左, 前, 0)`；该函数为文件私有，旧方向适配只能由绑定的控制任务修改目标。`Pulse_GetOutput` 返回四轮带符号 PWM，不直接写硬件。速度模式绕开位置锁定。主动转向独占航向环，非零角速度不会额外叠加保持修正。
- 采样值、命令邮箱、PID 状态、对外快照分别有明确写者。`WheelSample.total` 是 ISR 单写的无符号累计；任务只在拷贝四轮帧时暂存/恢复 PRIMASK，位置基准化不覆写 ISR。航向由 PIT 单写、独立读取，不能把两次读取视为硬件同步时间戳。保留原航向与级联控制之间的旋转、锁定和复位协作，不宣称所有算法已无状态。

## 任务与数据流

```mermaid
flowchart LR
    PIT[PIT CH0 每 50 ms] --> Sample[编码器帧和陀螺积分]
    Sample --> Ctrl[Motor_Task 优先级 2]
    Client[上层任务] --> Q[长度 1 速度覆盖队列]
    Client --> Mail[离散命令邮箱]
    Client --> Flags[独立停止及急停锁存]
    Q --> Ctrl
    Mail --> Ctrl
    Flags --> Ctrl
    Flags -->|仅急停立即清零| PWM[四路 PWM]
    Ctrl -->|受停机锁保护的输出| PWM
    Ctrl --> State[状态和反馈快照]
    State --> Client
    Ctrl --> Metrics[周期与资源统计]
    Log[日志生产者] -->|不等待| Async[16 条定长队列]
    Ctrl -->|状态变化，零等待| Events[16 项运动事件队列]
    Events --> Tel[Wifi_Task 优先级 1]
    Boot[24 项启动缓存] --> Tel
    Async --> Tel
    Tel --> Metrics
    Tel -->|格式化与过滤| Sink{DEBUG_MODE}
    Sink --> WiFi[WiFi UART 和 TCP]
    Sink --> Serial[UART1]
    Sink --> Off[关闭时编译移除日志]
    UART[UART4 ISR] --> FIFO[通用 FIFO]
```

启动保持电机为零；IMU 就绪之前不积分。控制任务先等待 2 s，之后按原 `vTaskDelay(pdMS_TO_TICKS(10))` 相对延时执行，B9 每次翻转。单步优先处理急停、已锁存故障和停止，再处理命令与时限；正常路径为航向更新 → 单环或级联 → 输出 → 发布快照。速度时限 250 ms，位移与转向 30 s，均从受理 tick 计算；超时停机锁存，清除后不自动重放。覆盖队列与邮箱只保留最近一条运动，不是动作队列。

急停是唯一上层可触发的即时清零路径：在任务临界区锁存并写四路零值；常规输出在相同锁保护下重新检查停止标志，防止被抢占的旧计算恢复输出。控制任务随后复位状态、发布故障。此机制依赖 CPU 和驱动可运行，不能替代独立的硬件断电。

日志模块参考 Zephyr 的延迟日志、等级过滤和限频设计，使用已有 FreeRTOS 队列。Wifi_Task 负责初始入网、TCP 建连失败重试及日志发送。Motor_Task 只在命令生命周期变化时零等待投递结构化事件，不格式化字符串；连续速度刷新只更新目标快照。启动记录和事件在消费端直接格式化输出，不回填文本队列。任一队列满均直接丢弃并计数。[输出字段与调试开关](../README.md#wifi-运行日志)。已连接时循环间隔 100 ms；未连接时每次尝试后等待 500 ms，驱动本身还可能耗时。没有在线连接质量保证或远程控制协议。任务/队列创建失败、堆分配失败、栈溢出或调度器返回进入停机保护；致命错误需要复位。`APP_GetDiagnostics` 用于上板读数，不以静态 map 推断实际栈余量。

## 构建与隔离验证

- 主配置 `iar/program/rt1064.ewp` → `nor_sdram_zf_dtcm`；IAR Embedded Workbench 9.2，IarBuild 9.2.2.10770，ARM 编译/链接工具 9.40.1.364。MIMXRT1064xxx6A、Cortex-M7、VFPv5_d16，`CCOptLevel=0`，`DEBUG`，`CPU_MIMXRT1064DVL6A`，XIP 外部 Flash 与启动头/DCD 启用，`iar/icf/MIMXRT1064xxxxx_flexspi_nor.icf`。未验证 MDK 或其他硬件。
- 对比内外库后，在仓库内部补 `SVC_Handler`、`PendSV_Handler` 声明，去掉通用头对 Timer/UART 的反向包含，沿用原有效 TCP 目标到板级配置；未覆盖 SDK、未改父级库。`.map` 实际解析为 `SVC_Handler`、`PendSV_Handler` → `portasm.o`，`SysTick_Handler` → `port.o`。未发现 SBF、Sokoban、OpenART、Vision_Map 业务符号。
- 独立构建时从 Git 列表选取现有源文件，复制到没有兄弟 `libraries/` 的独立目录；核验工程输入路径后执行 `IarBuild.exe ... -build nor_sdram_zf_dtcm -parallel 8 -log warnings`。同时检查任务、控制入口与故障钩子。额外在临时副本加 `__root` 地址引用并 `-make`，验证 13 个 Chassis 接口和 `APP_GetDiagnostics` 均能链接；不调用、不烧录。默认无上层调用者，链接器可删除未引用接口，探针镜像不作为交付固件。

新增 `Chassis_MovePulses` 后，独立副本及 14 个接口的链接检查均为 0 错误、0 警告。移除主机测试目录后，工作区再次全量构建通过，0 错误、0 警告；RO code / RW code / RO data / RW data 分别为 1210 / 63462 / 49906 / 80012 B。

启用 WiFi 异步事件日志后，`Motor_Task` 和 `Wifi_Task` 仍各占 512 字的任务栈预算，IAR 全量构建 0 错误、0 警告；RO code / RW code / RO data / RW data 为 1210 / 65314 / 51784 / 80624 B。运行时余量需上板读取。

### 完整运行日志：本次验收

IAR 9.2.2，`nor_sdram_zf_dtcm`，`-build`。工作区默认 WiFi、无父级库的独立副本 WiFi / UART1 / OFF 四次最终全量构建均为 **0 错误、0 警告**。曾有并行构建期间的中间文件缺失（`.o`、`.rsp`）；避免两个 IAR 实例同时操作同一输出目录。下表只比较相同工作区路径的默认 WiFi 镜像，单位 B。

| ILINK 指标 | 原异步日志 | 完整运行日志 | 增量 |
|---|---:|---:|---:|
| RO code | 1210 | 1210 | 0 |
| RW code | 65314 | 68450 | +3136 |
| RO data | 51784 | 54769 | +2985 |
| RW data | 80624 | 82850 | +2226 |
| Flash 地址跨度（自 0x70000000） | 59586 | 62571 | +2985 |
| heap_4 固定堆 | 65536 | 65536 | 0 |
| Motor_Task / Wifi_Task 栈 | 2048 / 2048 | 2048 / 2048 | 0 |

默认配置下，静态启动记录和消费端格式化缓冲各 384 B。队列在上述堆内申请，文本 16 × 128 B、事件 16 × 64 B、速度覆盖队列 1 × 60 B，未计队列控制块和分配器开销，不能在 RW data 上重复累加。OFF 不创建日志队列。`__write` 在串口版链接到 `zf_common_debug.o`。控制任务仅投递结构化事件；PIT 无日志调用。算法、配置、电机和硬件目录的 24 个文件与本轮开始时 SHA-256 一致。

临时目录 MSVC 单线程桩：三种模式分别覆盖四个等级和整组模块禁用；WiFi 默认等级下验证启动离线缓存、连接阶段与重试限频、同周期开始和完成、脉冲与毫米目标、最短角差、100 次速度刷新、停止、急停恢复、拒绝汇总、未标定和无 IMU、队满、超长分行、发送失败及 tick 回绕。另用仓库透传发送函数和模拟 RTS 校验全发、部分写入、超时及离线剩余字节数。未把桩、构建日志或固件纳入仓库。实际无线可靠性、栈高水位、堆低水位和控制周期抖动仍需上板验证。

### 原架构迁移阶段实测（新增脉冲 API 前，ILINK 分类，单位 B）

| 阶段 | 错误 / 警告 | RO code | RW code | RO data | RW data |
|---|---:|---:|---:|---:|---:|
| 0 原工程与原外部库副本 | 0 / 12 | 1210 | 63766 | 50199 | 85304 |
| 1 内部库与竞赛清理 | 0 / 0 | 1210 | 60220 | 47446 | 80288 |
| 2 控制与硬件拆分 | 0 / 0 | 1210 | 60156 | 47418 | 80200 |
| 3 标准 C 运动学 | 0 / 0 | 1210 | 60156 | 47418 | 80200 |
| 4 命令接口与状态机 | 0 / 0 | 1210 | 60156 | 47417 | 80200 |
| 5 两任务接入 | 0 / 0 | 1210 | 63302 | 49811 | 80660 |
| 最终工作区，全量构建 | 0 / 0 | 1210 | 63462 | 49908 | 80012 |
| 最终独立副本，全量构建 | 0 / 0 | 1210 | 63462 | 49959 | 81464 |
| 独立副本，强制保留 13 个接口 | 0 / 0 | 1210 | 66314 | 51942 | 81704 |

旧版 12 条警告中 4 条为隐式函数声明（Timer2_Init、Motor_Init、Encoder_Init、IMU660RB_Update），8 条为未引用变量或函数。新版均为零。阶段 3/4 尚未接入最终任务，未引用代码会被裁剪，不能用这两行估算模块成本。最终两行独立构建与工作区构建的绝对路径及链接布局不同，未假定二进制完全相同。

### 资源解读

| 指标 | 旧副本 | 最终工作区 | 最终独立副本 |
|---|---:|---:|---:|
| RO + RW code（B） | 64976 | 64672 | 64672 |
| Flash 布局末端（不含） | `0x7000E291` | `0x7000E16E` | `0x7000E1A1` |
| 从 `0x70000000` 起算跨度（B） | 58001 | 57710 | 57761 |
| DTCM P3–P5 与 P9 段大小之和（B） | 74366 | 69185 | 69185 |
| SDRAM P2 与 P11 合并块（B） | 70611 | 70195 | 71647 |
| CSTACK（B） | 4096 | 4096 | 4096 |
| heap_4 的 ucHeap（B） | 65536 | 65536 | 65536 |
| 两个常驻应用任务栈（32 位字） | 512 + 256 | 512 + 512 | 512 + 512 |

旧副本与独立副本相比，代码总量减少 304 B、RW data 减少 3840 B、Flash 跨度减少 240 B，但 SDRAM 合并块增加 1036 B。Flash 跨度包含空洞、启动信息及装载镜像，不是 `.out` 文件大小；可写代码在运行区执行，不能把 ILINK 的四列简单相加当作 Flash 或 RAM。堆已经包含在静态区内，动态申请的任务栈和队列不可重复相加。旧版另有自删除的 128 字启动任务，新版常驻任务总栈预算增加 1024 B。日志队列有效载荷仍为 16 × 128 B，另加一项速度队列与管理开销。两版均不含实测堆余量、栈峰值或周期抖动结论。

### 迁移验证记录（主机测试文件已移除）

| 检查 | 结果 |
|---|---|
| 基线与当前实现 | 254 项匹配；原版和当前版分别重编，219 行控制回放均无差异 |
| 运动学 | 零速度、轴向、四个斜向、顺逆旋转、组合、等比限速、720 组角度正逆回算、无效参数与转换通过 |
| 命令管理 | 出厂待标定、无 IMU、模拟标定三个进程通过；含创建失败、覆盖、模式切换、跨任务脉冲拒绝、时限及 tick 回绕、普通停止、立即急停清零与显式恢复 |
| 接入示例 | `examples/chassis_usage.c` 参加 MSVC 编译，不进入 IAR 启动链 |
| 仓库与资料 | `git diff --check` 通过，四份竞赛说明与迁移前备份逐文件 SHA-256 一致，无新构建产物列入变更 |

主机桩是单线程模型，任务身份切换为模拟，不能验证实际抢占、栈高水位、无线断线、硬件计数和停机延迟。编译命令见 [README](../README.md)。机械参数的作用范围见[接口说明](chassis.md)。
