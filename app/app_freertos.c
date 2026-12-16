#include "FreeRTOS.h"
#include "task.h"
#include "Motor.h"
#include "app_freertos.h"
#include "drive_control.h"
#include "logger.h"
#include "host_io.h"
#include "host_frames.h"

#define MOTOR_TASK_PRIORITY 2
#define MOTOR_TASK_STACK_WORDS 512
static RuntimeTask motorTask;

#define WIFI_TASK_PRIORITY 1
#define WIFI_TASK_STACK_WORDS 512
static RuntimeTask wifiTask;

static volatile AppDiagnostics diagnostics;

/**
 * @brief  底盘控制任务：读取采样、执行控制步并记录实际周期。
 * @note   不在此任务中格式化日志或发送网络数据。
 */
void Motor_Task(void *param)
{
    (void)param;
    Drive_ControlReady();
    uint32_t last = xTaskGetTickCount();
    for (;;)
    {
        /* 以两次循环起点的 tick 差统计周期，包含调度等待。 */
        uint32_t now = xTaskGetTickCount();
        diagnostics.last_period_ticks = now - last;
        if (diagnostics.last_period_ticks > diagnostics.max_period_ticks)
            diagnostics.max_period_ticks = diagnostics.last_period_ticks;
        last = now;
        Board_ToggleControlIndicator();
        Chassis_ControlStep();
        ++diagnostics.control_cycles;
        /* 沿用原相对延时，保持 PID 控制节奏。 */
        vTaskDelay(pdMS_TO_TICKS(CHASSIS_CONTROL_DELAY_MS));
    }
}

/**
 * @brief  WiFi 与日志任务：尝试连接、发送日志并采集系统资源数据。
 * @note   本任务不执行上位机帧解析，也不直接发送运动指令。
 */
void Wifi_Task(void *param)
{
    (void)param;
    bool connected = false;
#if LOG_WIFI_ENABLE
    LOG_I("WiFi", "Connecting");
#endif
#if DEBUG_MODE == DEBUG_MODE_SERIAL
    /* 在可能耗时的热点连接握手前输出启动日志。 */
    Logger_Service(false, &diagnostics);
#endif
    for (;;)
    {
        Runtime_SampleResources(motorTask, wifiTask, &diagnostics);
        if (!connected)
        {
            HostWifiResult result = Host_WifiConnect();
            connected = (result == HOST_WIFI_OK);
            if (connected) wifi_rx_frame = (wifi_frame_t){0};
            Logger_Link(result);
        }
        Logger_Service(connected, &diagnostics);
        /* 已连接时定期处理日志；未连接时延长下一次重试间隔。 */
        vTaskDelay(pdMS_TO_TICKS(connected ? 100 : 500));
    }
}

/**
 * @brief  初始化日志和底盘接口，创建两个常驻任务并启动调度器。
 * @note   初始化或创建任务失败时进入故障停机流程。
 */
void APP_FreeRTOS_Start(void)
{
    if (!Logger_Init()) Runtime_FailSafe(APP_QUEUES);
    LOG_BOOT("Log queues created");
    if (!Runtime_InitControl()) Runtime_FailSafe(APP_QUEUES);
    LOG_BOOT("Chassis initialized, waiting for Motor_Task");

    if (!Runtime_CreateTask(Motor_Task, "Motor_Task", MOTOR_TASK_STACK_WORDS,
                            MOTOR_TASK_PRIORITY, &motorTask))
        Runtime_FailSafe(APP_TASKS);

    LOG_BOOT("Motor_Task created");
    if (!Runtime_CreateTask(Wifi_Task, "Wifi_Task", WIFI_TASK_STACK_WORDS,
                            WIFI_TASK_PRIORITY, &wifiTask))
        Runtime_FailSafe(APP_TASKS);

    LOG_BOOT("Wifi_Task created");
    LOG_BOOT("Starting scheduler");
    Runtime_StartScheduler();
}
