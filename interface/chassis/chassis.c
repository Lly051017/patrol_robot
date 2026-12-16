#include "FreeRTOS.h"
#include "task.h"
/* 先包含 SDK 寄存器声明，避免 DEBUG_MODE 宏与同名寄存器字段冲突。 */
#include "Motor.h"
#include "chassis.h"
#include "drive_control.h"
#include "mecanum_kinematics.h"
#include "Encoder.h"
#include "attitude.h"
#include "IMU660RB.h"
#include "PID.h"
#include "imu_driver.h"
#include "chassis_config.h"
#include "control_config.h"
#include "logger.h"

/* 接口层负责两个底层模块的数据交换：驱动管理模式与安全状态，
 * PID 管理控制器历史状态，两者不直接互调。 */
static Speed_PID speed[WHEEL_COUNT];
_Static_assert(CASCADE_CH_L1 == WHEEL_L1 && CASCADE_CH_L2 == WHEEL_L2 &&
               CASCADE_CH_R1 == WHEEL_R1 && CASCADE_CH_R2 == WHEEL_R2,
               "PID and driver wheel order must match");

static void resetControl(void)
{
    Heading_Unlock();
    Cascade_PID_Clear_Position(0xff);
    Speed_PID_ResetWheels(speed);
}

static void finish(ChassisState status, ChassisResult cause)
{
    Motor_Stop();
    resetControl();
    Drive_End(status, cause);
}

static void begin(const DriveCycle *cycle, bool turning)
{
    /* 速度连续刷新只更新目标，不清除控制器历史状态。 */
    if (!cycle->refresh) resetControl();
    if (cycle->mode == CHASSIS_POSITION)
    {
        int32_t target[4];
        if ((cycle->forward != 0 || cycle->left != 0) && !Heading_Is_Locked()) Heading_Lock();
        Mecanum_PulseTargets(cycle->forward, cycle->left, 0, target);
        for (unsigned i = 0; i < 4; ++i) Cascade_PID_Set_Target(i, target[i]);
    }
    else if (turning)
    {
        /* 原航向控制器使用顺时针为正的角度，单位为度。 */
        Heading_Rotate(-cycle->turn, IMU660RB_Get_Heading());
    }
    Drive_ReportStart(cycle);
}

static void runVelocityPid(const WheelSample *sample)
{
    MecanumWheels target;
    if (!Drive_GetWheelSpeedTargets(IMU660RB_Get_Yaw_Offset(), &target))
    {
        finish(CHASSIS_FAULT, CHASSIS_BAD_ARGUMENT);
        return;
    }
    int32_t pwm[4];
    for (unsigned i = 0; i < 4; ++i)
    {
        speed[i].target_speed = target.v[i];
        Speed_PID_Calculate(&speed[i], (float)sample->delta[i]);
        pwm[i] = (int32_t)speed[i].output;
    }
    Drive_ApplyOutput(pwm);
}

static void runPid(const DriveCycle *cycle, const WheelSample *sample, bool turning)
{
    bool needsHeading;
    ChassisResult result = Drive_CheckRun(cycle->hold, &needsHeading);
    if (result != CHASSIS_OK)
    {
        finish(CHASSIS_FAULT, result);
        return;
    }
    if (!turning)
    {
        if (!needsHeading) Heading_Unlock();
        else if (!Heading_Is_Locked()) Heading_Lock();
    }
    /* 保留原有顺序，两次读取由 PIT 更新的航向角。 */
    float errorHeading = IMU660RB_Get_Heading();
    float measuredHeading = IMU660RB_Get_Heading();
    Heading_Update(errorHeading, measuredHeading);
    /* 速度模式直接走速度环，不受位置环锁定状态影响。 */
    if (cycle->mode == CHASSIS_VELOCITY)
    {
        runVelocityPid(sample);
        return;
    }
    Cascade_PID_Calculate(0xff);
    int32_t pwm[4];
    for (unsigned i = 0; i < 4; ++i)
        pwm[i] = Fuzzy_PID_Is_Locked(i) ? 0 : (int32_t)Cascade_PID_Get_Inner_Output(i);
    Drive_ApplyOutput(pwm);
    if (Heading_Is_Locked() && Fuzzy_PID_SyncLocked() && !IMU660RB_Is_Rotating()) Heading_Unlock();
    /* 转向由航向环判定到位；位移需等待四轮位置环均锁定。 */
    bool done = turning ? !IMU660RB_Is_Rotating() :
        (Fuzzy_PID_Is_Locked(0) && Fuzzy_PID_Is_Locked(1) && Fuzzy_PID_Is_Locked(2) && Fuzzy_PID_Is_Locked(3));
    if (done) finish(CHASSIS_COMPLETED, CHASSIS_OK);
}

/**
 * @brief  执行一次底盘控制步。
 * @note   先取得轮速快照并处理停止或故障，再计算输出，最后发布反馈。
 */
void Chassis_ControlStep(void)
{
    WheelSample sample = Encoder_Snapshot();
    Cascade_PID_Sample(&sample);
    DriveCycle cycle = Drive_PrepareCycle(&sample);
    if (cycle.end)
    {
        finish(cycle.endState, cycle.endCause);
    }
    else if (cycle.mode != CHASSIS_NONE && !cycle.stop)
    {
        bool turning = cycle.mode == CHASSIS_ROTATE || cycle.mode == CHASSIS_HEADING;
        if (cycle.begin) begin(&cycle, turning);
        runPid(&cycle, &sample, turning);
    }
    Drive_PublishCycle(&cycle, Heading_Is_Locked(), IMU660RB_Is_Rotating());
}

/* 供原板级入口和底盘任务使用的初始化接口。 */
_Static_assert(CHASSIS_CONTROL_DELAY_MS == CONTROL_DELAY_MS, "Preserve the original control delay");

void Init_IMU660RB(void)
{
    if (IMU_Init())
    {
#if LOG_AT(LOG_LEVEL_INFO) && LOG_IMU_ENABLE
        Logger_BootRecord(LOG_LEVEL_INFO, "IMU", "Initialized", 0);
#endif
        float offset = IMU_CalibrateBias();
        Heading_Init(offset);
        IMU_EnableSampling();
#if LOG_AT(LOG_LEVEL_INFO) && LOG_IMU_ENABLE
        Logger_BootRecord(LOG_LEVEL_INFO, "IMU", "Calibration completed offset_dps=%.4f", offset);
#endif
    }
    else
    {
#if LOG_ENABLED && LOG_IMU_ENABLE
        Logger_BootRecord(LOG_LEVEL_ERROR, "IMU", "Initialization failed", 0);
#endif
    }
}

bool Runtime_InitControl(void)
{
    static const MecanumCalibration calibration = CHASSIS_CALIBRATION;
    return Drive_Init(&calibration) == CHASSIS_OK;
}

/* 底盘应用的 FreeRTOS 调度与资源监测接口。 */
static volatile AppFailure failure;

void Runtime_FailSafe(AppFailure reason)
{
    Board_InhibitMotion();
    failure = reason;
    for (;;)
    {
        /* 通过调试器查看故障状态；此处不分配内存，不打印日志。 */
    }
}

void vApplicationMallocFailedHook(void)
{
    Runtime_FailSafe(APP_HEAP);
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    Runtime_FailSafe(APP_STACK);
}

bool Runtime_CreateTask(void (*entry)(void *), const char *name,
                        uint16_t stackWords, unsigned priority, RuntimeTask *out)
{
    if (!entry || !name || !stackWords || !out) return false;
    TaskHandle_t task;
    if (xTaskCreate(entry, name, stackWords, NULL, priority, &task) != pdPASS) return false;
    *out = task;
    return true;
}

void Runtime_StartScheduler(void)
{
    vTaskStartScheduler();
    Runtime_FailSafe(APP_SCHEDULER);
}

void Runtime_SampleResources(RuntimeTask control, RuntimeTask wifi, volatile AppDiagnostics *stats)
{
    stats->control_stack_free_words = uxTaskGetStackHighWaterMark(control);
    stats->telemetry_stack_free_words = uxTaskGetStackHighWaterMark(wifi);
    stats->min_heap_bytes = xPortGetMinimumEverFreeHeapSize();
    stats->free_heap_bytes = xPortGetFreeHeapSize();
}

AppDiagnostics Runtime_SnapshotDiagnostics(const volatile AppDiagnostics *stats)
{
    taskENTER_CRITICAL();
    AppDiagnostics snapshot = *stats;
    snapshot.failure = failure;
    taskEXIT_CRITICAL();
    return snapshot;
}
