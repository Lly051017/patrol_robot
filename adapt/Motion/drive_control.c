#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "Motor.h"
#include "drive_control.h"
#include "chassis_config.h"
#include "control_config.h"
#include "imu_driver.h"
#include "attitude.h"
#include "mecanum_kinematics.h"
#include <math.h>
#include <limits.h>

typedef struct {
    ChassisMode mode;
    uint32_t id;
    TickType_t submitted;
    MecanumWheels velocity;
    int32_t forward, left;
    float angle; /* 仅用于航向指令，单位：度 */
    bool explicitTurn;
#if LOG_MOTION_INFO
    LogInput input; /* 仅记录指令输入单位，不参与控制计算。 */
#endif
} Motion;

/* 提交方串行写入命令，不操作 PID 或硬件。
 * 单次运动指令和未处理的速度指令可相互覆盖，停止请求独立处理。 */
static struct {
    QueueHandle_t latest;
    Motion discrete;
    ChassisMode pending;
#if LOG_MOTION_INFO
    ChassisMode cancelled;
    uint32_t cancelledId;
#endif
    uint32_t sequence;
    bool stop, emergency, clear, hold;
    ChassisFeedback feedback;
    ChassisRejections rejected;
} port;

/* 运动模型启动后保持不变，其余可变控制状态由控制任务管理。 */
static MecanumModel model;
static float pulsesPerSpeed; /* 将 mm/s 换算为每 50 ms 的编码器脉冲数 */
static Motion active;
static ChassisFeedback state;

ChassisResult Drive_Init(const MecanumCalibration *cal)
{
    if (port.latest || !cal) return CHASSIS_BAD_ARGUMENT;
    /* 速度目标只保留最新一条；单次位移和转向使用独立邮箱。 */
    port.latest = xQueueCreate(1, sizeof(Motion));
    if (!port.latest) return CHASSIS_NO_MEMORY;
    state.calibrated = Mecanum_BuildModel(cal, &model);
    if (state.calibrated)
    {
        /* 将轮速换成一个编码器窗口内的脉冲数，与 PID 的输入单位一致。 */
        pulsesPerSpeed = model.pulses_per_mm * (ENCODER_WINDOW_MS / 1000.0f);
        const float maxDelta = pulsesPerSpeed * model.max_wheel_mm_s;
        state.calibrated = maxDelta > 0 && maxDelta <= INT16_MAX &&
                           isfinite(32768.0f / pulsesPerSpeed);
    }
    state.imu_valid = IMU_IsReady();
    port.hold = true;
    port.feedback = state;
    return CHASSIS_OK;
}

void Drive_ControlReady(void)
{
    if (!port.latest) return;
    state.state = CHASSIS_IDLE;
    DriveEvents_Ready(state.calibrated, state.imu_valid);
    taskENTER_CRITICAL();
    port.feedback = state;
    taskEXIT_CRITICAL();
}

ChassisFeedback Drive_GetFeedback(void)
{
    taskENTER_CRITICAL();
    ChassisFeedback snapshot = port.feedback;
    taskEXIT_CRITICAL();
    return snapshot;
}

static bool needs_heading(const Motion *cmd, bool hold)
{
    return cmd->mode == CHASSIS_ROTATE || cmd->mode == CHASSIS_HEADING ||
           (hold && (cmd->mode == CHASSIS_POSITION ||
                     (cmd->mode == CHASSIS_VELOCITY && !cmd->explicitTurn)));
}

/* 在与命令提交相同的临界区内调用。清空邮箱时一并清除数据，
 * 不保留已被覆盖的速度目标。 */
static void discard_pending(void)
{
    if (port.pending == CHASSIS_VELOCITY)
    {
        Motion discarded;
        (void)xQueueReceive(port.latest, &discarded, 0);
    }
    port.pending = CHASSIS_NONE;
}

ChassisRejections Drive_GetRejections(void)
{
    taskENTER_CRITICAL();
    ChassisRejections snapshot = port.rejected;
    taskEXIT_CRITICAL();
    return snapshot;
}

/* 指令提交方不格式化或发送日志，重复收到无效指令时也一样。 */
static ChassisResult reject_motion(ChassisMode mode, ChassisResult reason)
{
    taskENTER_CRITICAL();
    ++port.rejected.count;
    port.rejected.mode = mode;
    port.rejected.reason = reason;
    taskEXIT_CRITICAL();
    return reason;
}

static ChassisResult submit(Motion cmd, bool requiresModel)
{
    ChassisResult rc = CHASSIS_OK;
    taskENTER_CRITICAL();
    if (!port.latest || port.feedback.state == CHASSIS_STARTING) rc = CHASSIS_NOT_READY;
    else if (port.emergency || port.feedback.state == CHASSIS_FAULT) rc = CHASSIS_FAULT_LATCHED;
    else if (port.stop) rc = CHASSIS_STOP_PENDING;
    /* 未标定时拒绝依赖物理量换算的目标，不影响原脉冲指令。 */
    else if (requiresModel && !port.feedback.calibrated) rc = CHASSIS_UNCALIBRATED;
    else if (needs_heading(&cmd, port.hold) && !port.feedback.imu_valid) rc = CHASSIS_NO_IMU;
    else
    {
        cmd.submitted = xTaskGetTickCount();
        cmd.id = ++port.sequence;
        if (cmd.mode == CHASSIS_VELOCITY) xQueueOverwrite(port.latest, &cmd);
        else
        {
            discard_pending();
            port.discrete = cmd;
        }
        port.pending = cmd.mode;
    }
    taskEXIT_CRITICAL();
    return rc == CHASSIS_OK ? rc : reject_motion(cmd.mode, rc);
}

static ChassisResult submit_velocity(Motion *cmd, float vx, float vy, float wz)
{
    if (!isfinite(vx) || !isfinite(vy) || !isfinite(wz)) return reject_motion(CHASSIS_VELOCITY, CHASSIS_BAD_ARGUMENT);
    if (vx == 0 && vy == 0 && wz == 0) return Drive_Stop();
    cmd->explicitTurn = (wz != 0.0f);
    if (pulsesPerSpeed > 0 &&
        (!Mecanum_InverseKinematics(model.k_mm, (MecanumTwist){vx,vy,wz}, &cmd->velocity) ||
         !Mecanum_NormalizeWheelSpeed(model.max_wheel_mm_s, &cmd->velocity)))
        return reject_motion(CHASSIS_VELOCITY, CHASSIS_BAD_ARGUMENT);
    return submit(*cmd, true);
}

ChassisResult Drive_SetVelocity(float vx, float vy, float wz)
{
    Motion cmd = {.mode=CHASSIS_VELOCITY};
#if LOG_MOTION_INFO
    cmd.input = (LogInput){LOG_NATIVE, vx, vy, wz};
#endif
    return submit_velocity(&cmd, vx, vy, wz);
}

ChassisResult Drive_MoveVector(float speed_mm_s, float direction_deg)
{
    if (!isfinite(speed_mm_s) || !isfinite(direction_deg)) return reject_motion(CHASSIS_VELOCITY, CHASSIS_BAD_ARGUMENT);
    MecanumTwist t = Mecanum_Vector(speed_mm_s, direction_deg);
    Motion cmd = {.mode=CHASSIS_VELOCITY};
#if LOG_MOTION_INFO
    cmd.input = (LogInput){LOG_VECTOR, speed_mm_s, direction_deg, 0};
#endif
    return submit_velocity(&cmd, t.vx, t.vy, 0);
}

ChassisResult Drive_MoveRelative(float x_mm, float y_mm)
{
    if (!isfinite(x_mm) || !isfinite(y_mm)) return reject_motion(CHASSIS_POSITION, CHASSIS_BAD_ARGUMENT);
    float x = x_mm * model.pulses_per_mm, y = y_mm * model.pulses_per_mm;
    /* 为原位置 PD 中的求和、求差和误差计算预留数值范围。 */
    if (!(fabsf(x)+fabsf(y) < (float)(INT32_MAX/2))) return reject_motion(CHASSIS_POSITION, CHASSIS_BAD_ARGUMENT);
    Motion cmd = {.mode=CHASSIS_POSITION,.forward=(int32_t)roundf(x),.left=(int32_t)roundf(y)};
#if LOG_MOTION_INFO
    cmd.input = (LogInput){LOG_MM, x_mm, y_mm, 0};
#endif
    return submit(cmd, true);
}

ChassisResult Drive_MovePulses(int32_t forward, int32_t left)
{
    /* 保留原编码器单位；取负前先扩展位宽，避免 INT32_MIN 溢出。 */
    int64_t x = forward, y = left;
    if ((x < 0 ? -x : x) + (y < 0 ? -y : y) >= INT32_MAX / 2)
        return reject_motion(CHASSIS_POSITION, CHASSIS_BAD_ARGUMENT);
    if (!forward && !left) return Drive_Stop();
    Motion cmd = {.mode=CHASSIS_POSITION, .forward=forward, .left=left};
    return submit(cmd, false);
}

ChassisResult Drive_Rotate(float angle_deg)
{
    if (!isfinite(angle_deg) || fabsf(angle_deg)>180.0f) return reject_motion(CHASSIS_ROTATE, CHASSIS_BAD_ARGUMENT);
    return submit((Motion){.mode=CHASSIS_ROTATE,.angle=angle_deg}, false);
}

ChassisResult Drive_SetHeading(float yaw_deg)
{
    if (!isfinite(yaw_deg)) return reject_motion(CHASSIS_HEADING, CHASSIS_BAD_ARGUMENT);
    return submit((Motion){.mode=CHASSIS_HEADING,.angle=Mecanum_WrapDegrees(yaw_deg)}, false);
}

ChassisResult Drive_EnableHeadingHold(bool enable)
{
    ChassisResult rc = CHASSIS_OK;
    taskENTER_CRITICAL();
    if (!port.latest) rc = CHASSIS_NOT_READY;
    else if (enable && !port.feedback.imu_valid) rc = CHASSIS_NO_IMU;
    else port.hold = enable;
    taskEXIT_CRITICAL();
    return rc == CHASSIS_OK ? rc : reject_motion(CHASSIS_NONE, rc);
}

static ChassisResult stop_request(bool emergency)
{
    if (!port.latest) return reject_motion(CHASSIS_NONE, CHASSIS_NOT_READY);
    taskENTER_CRITICAL();
    port.stop = true;
    port.emergency |= emergency;
    /* 任务上下文的急停例外：返回前立即清零电机输出。
     * apply_output() 不会重新写入被抢占前计算的结果。 */
    if (emergency) Motor_Stop();
    port.clear = false;
#if LOG_MOTION_INFO
    if (port.pending != CHASSIS_NONE)
    {
        port.cancelled = port.pending;
        port.cancelledId = port.sequence;
    }
#endif
    discard_pending();
    taskEXIT_CRITICAL();
    return CHASSIS_OK;
}

ChassisResult Drive_Stop(void)
{
    return stop_request(false);
}
ChassisResult Drive_EmergencyStop(void)
{
    return stop_request(true);
}

ChassisResult Drive_ClearFault(void)
{
    ChassisResult rc = CHASSIS_OK;
    taskENTER_CRITICAL();
    if (!port.latest) rc = CHASSIS_NOT_READY;
    else if (port.stop || port.emergency) rc = CHASSIS_STOP_PENDING;
    else if (port.feedback.state == CHASSIS_FAULT) port.clear = true;
    taskEXIT_CRITICAL();
    return rc == CHASSIS_OK ? rc : reject_motion(CHASSIS_NONE, rc);
}

void Drive_End(ChassisState status, ChassisResult cause)
{
#if LOG_ENABLED && LOG_MOTION_ENABLE
    if (status != state.state || cause != state.error)
    {
        uint32_t id = active.mode != CHASSIS_NONE || status == CHASSIS_IDLE ? state.command_id : 0;
        DriveEvents_End(id, active.mode, status, cause);
    }
#endif
    active.mode = CHASSIS_NONE;
    state.mode = CHASSIS_NONE;
    state.state = status;
    state.error = cause;
}

void Drive_ApplyOutput(const int32_t pwm[4])
{
    /* 仅最终四路硬件输出与停止请求共用临界区。 */
    taskENTER_CRITICAL();
    if (!port.stop && !port.emergency) Motor_Apply(pwm);
    taskEXIT_CRITICAL();
}

bool Drive_GetWheelSpeedTargets(float correction, MecanumWheels *target)
{
    *target = active.velocity;
    for (int i = 0; i < 4; ++i)
   
   {
        target->v[i] = target->v[i]*pulsesPerSpeed + (i<2 ? -correction : correction);
    }
    return Mecanum_NormalizeWheelSpeed(model.max_wheel_mm_s*pulsesPerSpeed, target);
}

ChassisResult Drive_CheckRun(bool hold, bool *needsHeading)
{
    /* 速度需周期刷新；位移和转向使用单次运动超时。 */
    TickType_t timeout = active.mode == CHASSIS_VELOCITY ?
        pdMS_TO_TICKS(CHASSIS_VELOCITY_TIMEOUT_MS) : pdMS_TO_TICKS(CHASSIS_MOTION_TIMEOUT_MS);
    if ((TickType_t)(xTaskGetTickCount()-active.submitted) >= timeout) return CHASSIS_TIMEOUT;
    *needsHeading = needs_heading(&active, hold);
    return *needsHeading && !state.imu_valid ? CHASSIS_NO_IMU : CHASSIS_OK;
}

DriveCycle Drive_PrepareCycle(const WheelSample *sample)
{
    state.imu_valid = IMU_IsReady();
    if (state.imu_valid) state.yaw_deg = Mecanum_WrapDegrees(-IMU660RB_Get_Heading());
    for (int i=0; i<4; ++i)
    {
        state.wheel_delta[i] = sample->delta[i];
        if (state.calibrated) state.wheel_mm_s.v[i] = sample->delta[i] / pulsesPerSpeed;
    }
    state.velocity_valid = state.calibrated &&
        Mecanum_ForwardKinematics(model.k_mm,state.wheel_mm_s,&state.measured);

    /* 原子取出待处理目标和停止标志，控制计算在退出临界区后执行。 */
    Motion cmd = {0};
    taskENTER_CRITICAL();
    bool hold = port.hold, clear = port.clear, stop = port.stop, emergency = port.emergency;
    if (port.pending == CHASSIS_VELOCITY) (void)xQueueReceive(port.latest,&cmd,0);
    else if (port.pending != CHASSIS_NONE) cmd = port.discrete;
    port.pending = CHASSIS_NONE;
#if LOG_MOTION_INFO
    ChassisMode cancelled = port.cancelled;
    uint32_t cancelledId = port.cancelledId;
    port.cancelled = CHASSIS_NONE;
#endif
    port.clear = false;
    taskEXIT_CRITICAL();

    DriveCycle cycle = {.hold=hold, .stop=stop, .emergency=emergency};
#if LOG_MOTION_INFO
    cycle.cancelled = cancelled;
    cycle.cancelledId = cancelledId;
#endif
    /* 优先处理急停，其次处理既有故障和普通停止，最后才接收运动目标。 */
    if (emergency)
   
   {
        cycle.end = true;
        cycle.endState = CHASSIS_FAULT;
        cycle.endCause = CHASSIS_ESTOP;
    }
    else if (state.state == CHASSIS_FAULT)
   
   {
        cycle.end = clear && !stop;
        cycle.endState = CHASSIS_IDLE;
    }
    else if (stop)
   
   {
        cycle.end = true;
        cycle.endState = CHASSIS_ABORTED;
    }
    else if (cmd.mode != CHASSIS_NONE)
   
   {
        cycle.begin = true;
        cycle.refresh = cmd.mode == CHASSIS_VELOCITY && active.mode == CHASSIS_VELOCITY;
        if (!cycle.refresh && active.mode != CHASSIS_NONE)
       
       {
            DriveEvents_End(active.id, active.mode, CHASSIS_ABORTED, CHASSIS_OK);
        }
        active = cmd;
        state.command_id = cmd.id;
        state.state = CHASSIS_RUNNING;
        state.mode = cmd.mode;
        cycle.forward = cmd.forward;
        cycle.left = cmd.left;
        if (cmd.mode == CHASSIS_HEADING)
       
       {
            /* 将绝对航向目标与当前航向之差归一为最短转角。 */
            cycle.turn = Mecanum_WrapDegrees(cmd.angle - state.yaw_deg);
        }
    else if (cmd.mode == CHASSIS_ROTATE)
       
       {
            cycle.turn = cmd.angle;
        }
    }
    cycle.mode = active.mode;
    return cycle;
}

void Drive_ReportStart(const DriveCycle *cycle)
{
    (void)cycle;
    DriveEvents_Start(active.id, active.mode, &active.input, active.forward, active.left,
                      state.yaw_deg, cycle->turn, cycle->refresh);
}

void Drive_PublishCycle(const DriveCycle *cycle, bool headingLocked, bool rotating)
{
#if LOG_MOTION_INFO
    if (cycle->cancelled != CHASSIS_NONE)
        DriveEvents_Cancel(cycle->cancelledId, cycle->cancelled);
#endif
    state.hold_active = headingLocked && !rotating;
    DriveEvents_Hold(cycle->hold, state.hold_active, rotating ||
                      (active.mode == CHASSIS_VELOCITY && active.explicitTurn));
    taskENTER_CRITICAL();
    /* 保留本控制步执行期间提交的更高优先级请求。 */
    if (state.state == CHASSIS_FAULT) discard_pending();
    if (cycle->emergency) port.emergency = false;
    if (cycle->stop && !port.emergency) port.stop = false;
    port.feedback = state;
    taskEXIT_CRITICAL();
}
