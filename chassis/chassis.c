#include "chassis.h"
#include "chassis_internal.h"
#include "chassis_config.h"
#include "control_config.h"
#include "Encoder.h"
#include "imu_driver.h"
#include "IMU660RB.h"
#include "Motor.h"
#include "PID.h"
#include "pulse_motion.h"
#include "logger.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <math.h>
#include <limits.h>

typedef struct {
    ChassisMode mode;
    uint32_t id;
    TickType_t submitted;
    MecanumWheels velocity;
    int32_t forward, left;
    float angle; /* orientation commands only, degrees */
    bool explicit_turn;
#if LOG_MOTION_INFO
    LogInput input; /* Only the requested units, never used in control arithmetic. */
#endif
} Motion;

/* Producers serialize publication, never PID or hardware access. A discrete
 * command supersedes an unconsumed velocity and vice versa. Stops are separate. */
static struct {
    QueueHandle_t latest;
    Motion discrete;
    ChassisMode pending;
#if LOG_MOTION_INFO
    ChassisMode cancelled;
    uint32_t cancelled_id;
#endif
    uint32_t sequence;
    bool stop, emergency, clear, hold;
    ChassisFeedback feedback;
    ChassisRejections rejected;
} port;

/* Model is immutable after boot. All remaining mutable state is control-owned. */
static MecanumModel model;
static float pulses_per_speed; /* mm/s -> encoder pulses per 50 ms */
static Motion active;
static Speed_PID speed[4];
static ChassisFeedback state;

ChassisResult Chassis_Init(const MecanumCalibration *cal)
{
    if (port.latest || !cal) return CHASSIS_BAD_ARGUMENT;
    port.latest = xQueueCreate(1, sizeof(Motion));
    if (!port.latest) return CHASSIS_NO_MEMORY;
    state.calibrated = Mecanum_BuildModel(cal, &model);
    if (state.calibrated) {
        pulses_per_speed = model.pulses_per_mm * (ENCODER_WINDOW_MS / 1000.0f);
        const float max_delta = pulses_per_speed * model.max_wheel_mm_s;
        state.calibrated = max_delta > 0 && max_delta <= INT16_MAX &&
                           isfinite(32768.0f / pulses_per_speed);
    }
    state.imu_valid = IMU_IsReady();
    port.hold = true;
    port.feedback = state;
    return CHASSIS_OK;
}

void Chassis_ControlReady(void)
{
    if (!port.latest) return;
    Pulse_BindControlTask();
    state.state = CHASSIS_IDLE;
    Logger_Ready(state.calibrated, state.imu_valid);
    taskENTER_CRITICAL();
    port.feedback = state;
    taskEXIT_CRITICAL();
}

ChassisFeedback Chassis_GetFeedback(void)
{
    taskENTER_CRITICAL();
    ChassisFeedback snapshot = port.feedback;
    taskEXIT_CRITICAL();
    return snapshot;
}

ChassisState Chassis_GetState(void) { return Chassis_GetFeedback().state; }

static bool needs_heading(const Motion *cmd, bool hold)
{
    return cmd->mode == CHASSIS_ROTATE || cmd->mode == CHASSIS_HEADING ||
           (hold && (cmd->mode == CHASSIS_POSITION ||
                     (cmd->mode == CHASSIS_VELOCITY && !cmd->explicit_turn)));
}

/* Called under the same producer lock as publication. Remove the payload too,
 * rather than leaving a superseded velocity in a logically empty mailbox. */
static void discard_pending(void)
{
    if (port.pending == CHASSIS_VELOCITY) {
        Motion discarded;
        (void)xQueueReceive(port.latest, &discarded, 0);
    }
    port.pending = CHASSIS_NONE;
}

ChassisRejections Chassis_GetRejections(void)
{
    taskENTER_CRITICAL();
    ChassisRejections snapshot = port.rejected;
    taskEXIT_CRITICAL();
    return snapshot;
}

/* Producers never format or transmit logs, even on repeated invalid commands. */
static ChassisResult reject_motion(ChassisMode mode, ChassisResult reason)
{
    taskENTER_CRITICAL();
    ++port.rejected.count;
    port.rejected.mode = mode;
    port.rejected.reason = reason;
    taskEXIT_CRITICAL();
    return reason;
}

static ChassisResult submit(Motion cmd, bool requires_model)
{
    ChassisResult rc = CHASSIS_OK;
    taskENTER_CRITICAL();
    if (!port.latest || port.feedback.state == CHASSIS_STARTING) rc = CHASSIS_NOT_READY;
    else if (port.emergency || port.feedback.state == CHASSIS_FAULT) rc = CHASSIS_FAULT_LATCHED;
    else if (port.stop) rc = CHASSIS_STOP_PENDING;
    else if (requires_model && !port.feedback.calibrated) rc = CHASSIS_UNCALIBRATED;
    else if (needs_heading(&cmd, port.hold) && !port.feedback.imu_valid) rc = CHASSIS_NO_IMU;
    else {
        cmd.submitted = xTaskGetTickCount();
        cmd.id = ++port.sequence;
        if (cmd.mode == CHASSIS_VELOCITY) xQueueOverwrite(port.latest, &cmd);
        else {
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
    if (vx == 0 && vy == 0 && wz == 0) return Chassis_Stop();
    cmd->explicit_turn = (wz != 0.0f);
    if (pulses_per_speed > 0 &&
        (!Mecanum_InverseKinematics(model.k_mm, (MecanumTwist){vx,vy,wz}, &cmd->velocity) ||
         !Mecanum_NormalizeWheelSpeed(model.max_wheel_mm_s, &cmd->velocity)))
        return reject_motion(CHASSIS_VELOCITY, CHASSIS_BAD_ARGUMENT);
    return submit(*cmd, true);
}

ChassisResult Chassis_SetVelocity(float vx, float vy, float wz)
{
    Motion cmd = {.mode=CHASSIS_VELOCITY};
#if LOG_MOTION_INFO
    cmd.input = (LogInput){LOG_NATIVE, vx, vy, wz};
#endif
    return submit_velocity(&cmd, vx, vy, wz);
}

ChassisResult Chassis_MoveVector(float speed_mm_s, float direction_deg)
{
    if (!isfinite(speed_mm_s) || !isfinite(direction_deg)) return reject_motion(CHASSIS_VELOCITY, CHASSIS_BAD_ARGUMENT);
    MecanumTwist t = Mecanum_Vector(speed_mm_s, direction_deg);
    Motion cmd = {.mode=CHASSIS_VELOCITY};
#if LOG_MOTION_INFO
    cmd.input = (LogInput){LOG_VECTOR, speed_mm_s, direction_deg, 0};
#endif
    return submit_velocity(&cmd, t.vx, t.vy, 0);
}

ChassisResult Chassis_MoveRelative(float x_mm, float y_mm)
{
    if (!isfinite(x_mm) || !isfinite(y_mm)) return reject_motion(CHASSIS_POSITION, CHASSIS_BAD_ARGUMENT);
    float x = x_mm * model.pulses_per_mm, y = y_mm * model.pulses_per_mm;
    /* Leave room for the sum/difference and position error in the legacy PD. */
    if (!(fabsf(x)+fabsf(y) < (float)(INT32_MAX/2))) return reject_motion(CHASSIS_POSITION, CHASSIS_BAD_ARGUMENT);
    Motion cmd = {.mode=CHASSIS_POSITION,.forward=(int32_t)roundf(x),.left=(int32_t)roundf(y)};
#if LOG_MOTION_INFO
    cmd.input = (LogInput){LOG_MM, x_mm, y_mm, 0};
#endif
    return submit(cmd, true);
}

ChassisResult Chassis_MovePulses(int32_t forward, int32_t left)
{
    /* Original encoder units; widen before negation to handle INT32_MIN. */
    int64_t x = forward, y = left;
    if ((x < 0 ? -x : x) + (y < 0 ? -y : y) >= INT32_MAX / 2)
        return reject_motion(CHASSIS_POSITION, CHASSIS_BAD_ARGUMENT);
    if (!forward && !left) return Chassis_Stop();
    Motion cmd = {.mode=CHASSIS_POSITION, .forward=forward, .left=left};
    return submit(cmd, false);
}

ChassisResult Chassis_Rotate(float angle_deg)
{
    if (!isfinite(angle_deg) || fabsf(angle_deg)>180.0f) return reject_motion(CHASSIS_ROTATE, CHASSIS_BAD_ARGUMENT);
    return submit((Motion){.mode=CHASSIS_ROTATE,.angle=angle_deg}, false);
}

ChassisResult Chassis_SetHeading(float yaw_deg)
{
    if (!isfinite(yaw_deg)) return reject_motion(CHASSIS_HEADING, CHASSIS_BAD_ARGUMENT);
    return submit((Motion){.mode=CHASSIS_HEADING,.angle=Mecanum_WrapDegrees(yaw_deg)}, false);
}

ChassisResult Chassis_EnableHeadingHold(bool enable)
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
    /* Task-context safety exception: cut power demand before returning.
     * apply_output() cannot re-apply a preempted control calculation. */
    if (emergency) Motor_Stop();
    port.clear = false;
#if LOG_MOTION_INFO
    if (port.pending != CHASSIS_NONE) {
        port.cancelled = port.pending;
        port.cancelled_id = port.sequence;
    }
#endif
    discard_pending();
    taskEXIT_CRITICAL();
    return CHASSIS_OK;
}

ChassisResult Chassis_Stop(void) { return stop_request(false); }
ChassisResult Chassis_EmergencyStop(void) { return stop_request(true); }

ChassisResult Chassis_ClearFault(void)
{
    ChassisResult rc = CHASSIS_OK;
    taskENTER_CRITICAL();
    if (!port.latest) rc = CHASSIS_NOT_READY;
    else if (port.stop || port.emergency) rc = CHASSIS_STOP_PENDING;
    else if (port.feedback.state == CHASSIS_FAULT) port.clear = true;
    taskEXIT_CRITICAL();
    return rc == CHASSIS_OK ? rc : reject_motion(CHASSIS_NONE, rc);
}

static void reset_control(void)
{
    Heading_Unlock();
    Cascade_PID_Clear_Position(0xff);
    Speed_PID_ResetWheels(speed);
}

static void finish(ChassisState status, ChassisResult cause)
{
    Motor_Stop();
    reset_control();
#if LOG_ENABLED && LOG_MOTION_ENABLE
    if (status != state.state || cause != state.error) {
        uint32_t id = active.mode != CHASSIS_NONE || status == CHASSIS_IDLE ? state.command_id : 0;
        Logger_End(id, active.mode, status, cause);
    }
#endif
    active.mode = CHASSIS_NONE;
    state.mode = CHASSIS_NONE;
    state.state = status;
    state.error = cause;
}

static void begin(Motion next)
{
    bool refresh = next.mode == CHASSIS_VELOCITY && active.mode == CHASSIS_VELOCITY;
    if (!refresh) {
        if (active.mode != CHASSIS_NONE)
            Logger_End(active.id, active.mode, CHASSIS_ABORTED, CHASSIS_OK);
        reset_control();
    }
    active = next;
    state.command_id = next.id;
    state.state = CHASSIS_RUNNING;
    state.mode = next.mode;
    float angle = 0;
    if (next.mode == CHASSIS_POSITION) {
        Pulse_Move(next.left,next.forward,0);
    } else if (next.mode == CHASSIS_ROTATE || next.mode == CHASSIS_HEADING) {
        angle = next.mode == CHASSIS_HEADING ?
                      Mecanum_WrapDegrees(next.angle - state.yaw_deg) : next.angle;
        /* The IMU/legacy relative command is clockwise positive. */
        Heading_Rotate(-angle);
    }
    Logger_Start(next.id, next.mode, &next.input, next.forward, next.left,
                 state.yaw_deg, angle, refresh);
}

static void apply_output(const int32_t pwm[4])
{
    /* Only the final four hardware writes share the stop request lock. */
    taskENTER_CRITICAL();
    if (!port.stop && !port.emergency) Motor_Apply(pwm);
    taskEXIT_CRITICAL();
}

static void velocity_step(const WheelSample *sample)
{
    MecanumWheels target = active.velocity;
    float correction = IMU660RB_Get_Yaw_Offset();
    for (int i=0; i<4; ++i)
        target.v[i] = target.v[i]*pulses_per_speed + (i<2 ? -correction : correction);
    if (!Mecanum_NormalizeWheelSpeed(model.max_wheel_mm_s*pulses_per_speed, &target)) {
        finish(CHASSIS_FAULT,CHASSIS_BAD_ARGUMENT);
        return;
    }
    int32_t pwm[4];
    for (int i=0; i<4; ++i) {
        speed[i].target_speed = target.v[i];
        Speed_PID_Calculate(&speed[i], (float)sample->delta[i]);
        pwm[i] = (int32_t)speed[i].output;
    }
    apply_output(pwm);
}

static void update(const WheelSample *sample, bool hold)
{
    TickType_t timeout = active.mode == CHASSIS_VELOCITY ?
        pdMS_TO_TICKS(CHASSIS_VELOCITY_TIMEOUT_MS) : pdMS_TO_TICKS(CHASSIS_MOTION_TIMEOUT_MS);
    if ((TickType_t)(xTaskGetTickCount()-active.submitted) >= timeout) {
        finish(CHASSIS_FAULT, CHASSIS_TIMEOUT);
        return;
    }
    bool turning = active.mode == CHASSIS_ROTATE || active.mode == CHASSIS_HEADING;
    bool heading = needs_heading(&active, hold);
    if (heading && !state.imu_valid) {
        finish(CHASSIS_FAULT,CHASSIS_NO_IMU);
        return;
    }
    if (!turning) {
        if (!heading) Heading_Unlock();
        else if (!Heading_Is_Locked()) Heading_Lock();
    }
    Heading_Update();
    if (active.mode == CHASSIS_VELOCITY) {
        velocity_step(sample);
        return;
    }
    Cascade_PID_Calculate(0xff);
    int32_t pwm[4];
    Pulse_GetOutput(pwm);
    apply_output(pwm);
    Motor_Heading_AutoUpdate();
    bool done = turning ? !IMU660RB_Is_Rotating() :
        (Fuzzy_PID_Is_Locked(0) && Fuzzy_PID_Is_Locked(1) &&
         Fuzzy_PID_Is_Locked(2) && Fuzzy_PID_Is_Locked(3));
    if (done) finish(CHASSIS_COMPLETED, CHASSIS_OK);
}

void Chassis_ControlStep(void)
{
    WheelSample sample = Encoder_Snapshot();
    Cascade_PID_Sample(&sample);
    state.imu_valid = IMU_IsReady();
    if (state.imu_valid) state.yaw_deg = Mecanum_WrapDegrees(-IMU660RB_Get_Heading());
    for (int i=0; i<4; ++i) {
        state.wheel_delta[i] = sample.delta[i];
        if (state.calibrated) state.wheel_mm_s.v[i] = sample.delta[i] / pulses_per_speed;
    }
    state.velocity_valid = state.calibrated &&
        Mecanum_ForwardKinematics(model.k_mm,state.wheel_mm_s,&state.measured);

    Motion cmd = {0};
    taskENTER_CRITICAL();
    bool hold = port.hold, clear = port.clear, stop = port.stop, emergency = port.emergency;
    if (port.pending == CHASSIS_VELOCITY) (void)xQueueReceive(port.latest,&cmd,0);
    else if (port.pending != CHASSIS_NONE) cmd = port.discrete;
    port.pending = CHASSIS_NONE;
#if LOG_MOTION_INFO
    ChassisMode cancelled = port.cancelled;
    uint32_t cancelled_id = port.cancelled_id;
    port.cancelled = CHASSIS_NONE;
#endif
    port.clear = false;
    taskEXIT_CRITICAL();

    if (emergency) finish(CHASSIS_FAULT, CHASSIS_ESTOP);
    else if (state.state == CHASSIS_FAULT) {
        if (clear && !stop) finish(CHASSIS_IDLE, CHASSIS_OK);
    } else if (stop) finish(CHASSIS_ABORTED, CHASSIS_OK);
    else {
        if (cmd.mode != CHASSIS_NONE) begin(cmd);
        if (active.mode != CHASSIS_NONE) update(&sample,hold);
    }
#if LOG_MOTION_INFO
    if (cancelled != CHASSIS_NONE) Logger_Cancel(cancelled_id, cancelled);
#endif
    state.hold_active = Heading_Is_Locked() && !IMU660RB_Is_Rotating();
    Logger_Hold(hold, state.hold_active, IMU660RB_Is_Rotating() ||
                (active.mode == CHASSIS_VELOCITY && active.explicit_turn));
    taskENTER_CRITICAL();
    /* Do not erase a higher-priority request posted during this step. */
    if (state.state == CHASSIS_FAULT) discard_pending();
    if (emergency) port.emergency = false;
    if (stop && !port.emergency) port.stop = false;
    port.feedback = state;
    taskEXIT_CRITICAL();
}
