# V2.0 修改文件清单

比较基线 `234f4cc` 与本次交付工作区。下方按文件路径列出；未提交的源码和文档也是构建或交付所需文件，不能只导出 `git diff`。未暂存、提交或推送。

## 四层重构增量（当前）

- `adapt/Motion/`：新增麦克纳姆运动学、驱动命令/保护状态机和结构化事件队列；`adapt/IMU/` 集中传感器和积分；`adapt/Communication/` 只管理原始 UART/TCP 数据。
- `algorithm/control/`：仅保留 PID；航向环改由接口传入原有测量值，不依赖 IMU 驱动。没有修改控制参数文件。
- `interface/`：提供公共 Chassis、上位机传输、诊断日志及调度入口，组合两个底层模块但不处理应用协议。
- `app/`：原两个常驻任务及连接流程，不定义 `main()`，不实现帧解析。`config/` 管理共享值类型、WiFi 配置和日志宏。
- `user/` 全部内容不改，IAR 以原 `user/src/main.c` 为唯一入口，仍使用原中断代码。分层和 IAR 清单在临时目录验证，不在仓库保留检查脚本或恢复测试目录。

## 文件合并

- UART1 调试输出归入 `adapt/Communication/UART.c`，B9 指示灯和故障停机归入 `adapt/Motion/Motor.c`。
- 可选上位机帧处理及 UART/TCP 收发封装归入 `interface/protocol/host_frames.c`，分别通过 `host_frames.h`、`host_io.h` 对外声明；日志单独放在 `interface/log/`。
- 原启动、FreeRTOS 封装及声明归入 `interface/chassis/chassis.c/.h`，不改变算法、任务行为或 `user/src/main.c`。

## 运行日志增量（历史）

- `adapt/Communication/debug_config.h` 保留单行模式选择，增加等级、模块开关、周期和容量。`adapt/Communication/logger.c`、`logger.h` 集中管理启动缓存、事件与文本队列、格式化及统计，加入 `iar/program/rt1064.ewp`。
- `user/src/main.c`、`adapt/IMU/imu_driver.c` 记录初始化；`application/App_FreeRTOS.c`、`App_FreeRTOS.h` 接入服务和诊断；`chassis/chassis.c` 在执行点记录运动目标与结果。
- `adapt/Communication/wifi.c`、`wifi.h` 区分连接阶段，兼容原日志调用。`libraries/zf_device/zf_device_wifi_uart.c` 修正仓库内部透传发送的未写字节计数。
- `README.md`、`docs/architecture.md`、本清单更新使用与验收说明。以下为架构迁移当时的历史清单，不表示后来删除的示例、归档或测试资料仍存在。

## 范围与迁移关系

- `adapt/Control/` → `algorithm/control/`，IMU 采集拆至 `adapt/IMU/`，航向积分拆至 `algorithm/estimation/`。原车四方向与位置目标映射从 `adapt/Motion/Motor.c` 提取到 `chassis/pulse_motion.c`。原 `#if 0` 直行试验仅移至 `docs/legacy/*.txt`。
- SBF、执行接口、视觉地图退出运行工程。原 `Algorithm_Processor/` 中的四份说明保留在 `docs/legacy/competition/`，其原目录不恢复。调试记录、其他历史参数文档不做批量修改。
- 工程仅改仓库内 IAR 项目、逐飞通用头和中断声明、FreeRTOS 配置。不修改父目录 `libraries/`。主机测试及验证脚本已删除。示例、归档和构建日志不参与实车启动。
- 用户此前删除的竞赛测试文件未恢复；用户的 `Crazy-Car-V2.0-底盘架构升级.md` 保留且不改写。这两项不计入下方本次清单。

## 原位修改（18）

- `adapt/Communication/UART.c`
- `adapt/Communication/UART.h`
- `adapt/Communication/debug_config.h`
- `adapt/Communication/wifi.c`
- `adapt/Communication/wifi.h`
- `adapt/Hardware/Encoder.c`
- `adapt/Hardware/Encoder.h`
- `adapt/Hardware/Timer.c`
- `adapt/Motion/Motor.c`
- `adapt/Motion/Motor.h`
- `application/App_FreeRTOS.c`
- `application/App_FreeRTOS.h`
- `iar/program/rt1064.ewp`
- `libraries/freertos/FreeRTOSConfig.h`
- `libraries/zf_common/zf_common_headfile.h`
- `libraries/zf_common/zf_common_vector.h`
- `user/src/isr.c`
- `user/src/main.c`

## 旧路径移除或迁移（20）

- `Algorithm_Processor/README.md`
- `Algorithm_Processor/SBF.c`
- `Algorithm_Processor/SBF.h`
- `Algorithm_Processor/SBF_Car_Interface.c`
- `Algorithm_Processor/SBF_Car_Interface.h`
- `Algorithm_Processor/SBF_推箱子方案设计文档.md`
- `Algorithm_Processor/SBF使用文档.md`
- `Algorithm_Processor/SBF算法说明.md`
- `adapt/Control/Fuzzy_Pid.c`
- `adapt/Control/Fuzzy_Pid.h`
- `adapt/Control/IMU660RB.c`
- `adapt/Control/IMU660RB.h`
- `adapt/Control/PID.c`
- `adapt/Control/PID.h`
- `adapt/Control/Speed_PID.c`
- `adapt/Control/Speed_PID.h`
- `adapt/Motion/Straight_Drive.c`
- `adapt/Motion/Straight_Drive.h`
- `adapt/Vision/Vision_Map.c`
- `adapt/Vision/Vision_Map.h`

## 新增或迁入（36）

- `README.md`
- `adapt/IMU/imu_driver.c`
- `adapt/IMU/imu_driver.h`
- `algorithm/control/Fuzzy_Pid.c`
- `algorithm/control/Fuzzy_Pid.h`
- `algorithm/control/IMU660RB.c`
- `algorithm/control/IMU660RB.h`
- `algorithm/control/PID.c`
- `algorithm/control/PID.h`
- `algorithm/control/Speed_PID.c`
- `algorithm/control/Speed_PID.h`
- `algorithm/estimation/attitude.c`
- `algorithm/estimation/attitude.h`
- `algorithm/kinematics/mecanum_kinematics.c`
- `algorithm/kinematics/mecanum_kinematics.h`
- `chassis/chassis.c`
- `chassis/chassis.h`
- `chassis/chassis_internal.h`
- `chassis/pulse_motion.c`
- `chassis/pulse_motion.h`
- `config/board_config.h`
- `config/chassis_config.h`
- `config/control_config.h`
- `config/wheel_sample.h`
- `docs/architecture.md`
- `docs/baseline.sha256`
- `docs/changes.md`
- `docs/chassis.md`
- `docs/control-baseline.md`
- `docs/legacy/Straight_Drive.c.txt`
- `docs/legacy/Straight_Drive.h.txt`
- `docs/legacy/competition/README.md`
- `docs/legacy/competition/SBF_推箱子方案设计文档.md`
- `docs/legacy/competition/SBF使用文档.md`
- `docs/legacy/competition/SBF算法说明.md`
- `examples/chassis_usage.c`
