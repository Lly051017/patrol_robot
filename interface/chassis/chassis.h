#ifndef CHASSIS_H
#define CHASSIS_H
#include "chassis_config.h"

/* 底盘应用初始化、任务调度与运行诊断接口。 */
typedef enum { APP_OK, APP_QUEUES, APP_TASKS, APP_SCHEDULER, APP_STACK, APP_HEAP } AppFailure;
typedef struct {
    uint32_t control_cycles, last_period_ticks, max_period_ticks;
    uint32_t control_stack_free_words, telemetry_stack_free_words;
    uint32_t min_heap_bytes, log_drops;
    AppFailure failure;
    uint32_t free_heap_bytes, event_depth, text_depth;
    uint32_t event_drops, text_drops, log_truncated, tx_failures;
} AppDiagnostics;

/* 保留原 user/src/main.c 使用的板级初始化接口。 */
void Init_IMU660RB(void);

/* 底盘控制任务使用的控制步接口，不直接访问 GPIO 或 PID。 */
bool Runtime_InitControl(void);
void Chassis_ControlStep(void);

/* 提供给任务调度器的控制延时，不是 PID 参数。 */
enum { CHASSIS_CONTROL_DELAY_MS = 10u };
/* 应用任务调度封装。任务入口由 FreeRTOS 调用，接口层不调用应用函数。
 * 调用方无需访问任务句柄的内部结构。 */
typedef void *RuntimeTask;
bool Runtime_CreateTask(void (*entry)(void *), const char *name,
                        uint16_t stackWords, unsigned priority, RuntimeTask *out);
void Runtime_StartScheduler(void);
void Runtime_FailSafe(AppFailure reason);
void Runtime_SampleResources(RuntimeTask control, RuntimeTask wifi, volatile AppDiagnostics *stats);
AppDiagnostics Runtime_SnapshotDiagnostics(const volatile AppDiagnostics *stats);
#endif
