#include "App_FreeRTOS.h"
#include "FreeRTOS.h"
#include "task.h"
#include "chassis.h"
#include "chassis_internal.h"
#include "chassis_config.h"
#include "control_config.h"
#include "Motor.h"
#include "wifi.h"
#include "logger.h"

#define Motor_Task_PRIORITY 2
#define Motor_Task_STACK_SIZE 512
TaskHandle_t Motor_Task_Handle;
void Motor_Task(void *param);

#define Wifi_Task_PRIORITY 1
#define Wifi_Task_STACK_SIZE 512
TaskHandle_t Wifi_Task_Handle;
void Wifi_Task(void *param);

static volatile AppDiagnostics diagnostics;

/* Scheduler/heap/stack failure: no logging, allocation or dependency on a task. */
static void fail_safe(AppFailure reason)
{
    __disable_irq();
    Motor_Stop();
    diagnostics.failure = reason;
    for (;;) { }
}

void vApplicationMallocFailedHook(void)
{
    fail_safe(APP_HEAP);
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    fail_safe(APP_STACK);
}

AppDiagnostics APP_GetDiagnostics(void)
{
    taskENTER_CRITICAL();
    AppDiagnostics snapshot = diagnostics;
    taskEXIT_CRITICAL();
    return snapshot;
}

void Motor_Task(void *param)
{
    (void)param;
    Chassis_ControlReady();
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        diagnostics.last_period_ticks = now - last;
        if (diagnostics.last_period_ticks > diagnostics.max_period_ticks)
            diagnostics.max_period_ticks = diagnostics.last_period_ticks;
        last = now;
        gpio_toggle_level(B9);
        Chassis_ControlStep();
        ++diagnostics.control_cycles;
        /* Keep the original relative delay: do not silently retime the PID. */
        vTaskDelay(pdMS_TO_TICKS(CONTROL_DELAY_MS));
    }
}

void Wifi_Task(void *param)
{
    (void)param;
    bool connected = false;
#if LOG_WIFI_ENABLE
    LOG_I("WiFi", "Connecting");
#endif
#if DEBUG_MODE == DEBUG_MODE_SERIAL
    /* Print boot records before the potentially slow AP handshake. */
    Logger_Service(false, &diagnostics);
#endif
    for (;;) {
        diagnostics.control_stack_free_words = uxTaskGetStackHighWaterMark(Motor_Task_Handle);
        diagnostics.telemetry_stack_free_words = uxTaskGetStackHighWaterMark(Wifi_Task_Handle);
        diagnostics.min_heap_bytes = xPortGetMinimumEverFreeHeapSize();
        diagnostics.free_heap_bytes = xPortGetFreeHeapSize();
        if (!connected) {
            unsigned result = wifi_module_init();
            connected = (result == WIFI_INIT_OK);
            Logger_Link(result);
        }
        Logger_Service(connected, &diagnostics);
        vTaskDelay(pdMS_TO_TICKS(connected ? 100 : 500));
    }
}

void APP_FreeRTOS_Start(void)
{
    static const MecanumCalibration cal = CHASSIS_CALIBRATION;
    BaseType_t result;

    if (!Logger_Init()) fail_safe(APP_QUEUES);
    LOG_BOOT("Log queues created");
    if (Chassis_Init(&cal) != CHASSIS_OK) fail_safe(APP_QUEUES);
    LOG_BOOT("Chassis initialized, waiting for Motor_Task");

    result = xTaskCreate(Motor_Task, "Motor_Task", Motor_Task_STACK_SIZE, NULL, Motor_Task_PRIORITY, &Motor_Task_Handle);
    if (result != pdPASS) fail_safe(APP_TASKS);

    LOG_BOOT("Motor_Task created");
    result = xTaskCreate(Wifi_Task, "Wifi_Task", Wifi_Task_STACK_SIZE, NULL, Wifi_Task_PRIORITY, &Wifi_Task_Handle);
    if (result != pdPASS) fail_safe(APP_TASKS);

    LOG_BOOT("Wifi_Task created");
    LOG_BOOT("Starting scheduler");
    vTaskStartScheduler();
    fail_safe(APP_SCHEDULER);
}
