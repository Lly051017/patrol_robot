#ifndef DRIVE_CONTROL_H
#define DRIVE_CONTROL_H
#include "chassis_config.h"
#include "wheel_sample.h"
#include "drive_events.h"

/* 命令邮箱、安全状态、运动学及电机输出接口。 */
/* 累计诊断数据，不表示当前指令的执行状态。 */
typedef struct {
    uint32_t count;
    ChassisMode mode;
    ChassisResult reason;
} ChassisRejections;
ChassisRejections Drive_GetRejections(void);


ChassisResult Drive_Init(const MecanumCalibration *cal);
ChassisResult Drive_SetVelocity(float vx, float vy, float wz);
ChassisResult Drive_MoveVector(float speed, float direction);
ChassisResult Drive_MoveRelative(float forward, float left);
ChassisResult Drive_MovePulses(int32_t forward, int32_t left);
ChassisResult Drive_Rotate(float angle);
ChassisResult Drive_SetHeading(float yaw);
ChassisResult Drive_EnableHeadingHold(bool enable);
ChassisResult Drive_Stop(void);
ChassisResult Drive_EmergencyStop(void);
ChassisResult Drive_ClearFault(void);
ChassisFeedback Drive_GetFeedback(void);

typedef struct
{
    bool begin, refresh, end, hold, stop, emergency;
    ChassisState endState;
    ChassisResult endCause;
    ChassisMode mode;
    int32_t forward, left;
    float turn;
#if LOG_MOTION_INFO
    ChassisMode cancelled;
    uint32_t cancelledId;
#endif
} DriveCycle;

void Drive_ControlReady(void);
DriveCycle Drive_PrepareCycle(const WheelSample *sample);
void Drive_ReportStart(const DriveCycle *cycle);
ChassisResult Drive_CheckRun(bool hold, bool *needsHeading);
bool Drive_GetWheelSpeedTargets(float correction, MecanumWheels *target);
void Drive_ApplyOutput(const int32_t pwm[4]);
void Drive_End(ChassisState status, ChassisResult cause);
void Drive_PublishCycle(const DriveCycle *cycle, bool headingLocked, bool rotating);
#endif
