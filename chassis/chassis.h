#ifndef CHASSIS_H
#define CHASSIS_H
#include <stdint.h>
#include <stdbool.h>
#include "mecanum_kinematics.h"

/* Task context only. +x forward, +y left, +yaw CCW. No call waits for motion. */
typedef enum {
    CHASSIS_OK, CHASSIS_NOT_READY, CHASSIS_BAD_ARGUMENT, CHASSIS_UNCALIBRATED,
    CHASSIS_NO_IMU, CHASSIS_NO_MEMORY, CHASSIS_STOP_PENDING, CHASSIS_FAULT_LATCHED,
    CHASSIS_TIMEOUT, CHASSIS_ESTOP
} ChassisResult;
typedef enum {
    CHASSIS_STARTING, CHASSIS_IDLE, CHASSIS_RUNNING, CHASSIS_COMPLETED,
    CHASSIS_ABORTED, CHASSIS_FAULT
} ChassisState;
typedef enum {
    CHASSIS_NONE, CHASSIS_VELOCITY, CHASSIS_POSITION, CHASSIS_ROTATE, CHASSIS_HEADING
} ChassisMode;
typedef struct {
    uint32_t command_id;
    ChassisState state;
    ChassisMode mode;
    ChassisResult error;
    bool calibrated, imu_valid, hold_active;
    float yaw_deg;                    /* [-180,180], valid iff imu_valid */
    int16_t wheel_delta[4];           /* L1,L2,R1,R2, pulses in last PIT window */
    bool velocity_valid;
    MecanumWheels wheel_mm_s;         /* valid iff velocity_valid */
    MecanumTwist measured;            /* wheel-derived mm/s, mm/s, rad/s */
} ChassisFeedback;

/* Once at boot, before starting tasks. Geometry is needed only for metric commands and velocity feedback. */
ChassisResult Chassis_Init(const MecanumCalibration *cal);
ChassisResult Chassis_SetVelocity(float vx, float vy, float wz);
ChassisResult Chassis_MoveVector(float speed, float direction_deg);
ChassisResult Chassis_MoveRelative(float x_mm, float y_mm);
/* Relative displacement in encoder pulses, not mm. Both zero requests stop. */
ChassisResult Chassis_MovePulses(int32_t forward, int32_t left);
ChassisResult Chassis_Rotate(float angle_deg); /* signed shortest turn, |angle| <= 180 */
ChassisResult Chassis_SetHeading(float yaw_deg);
ChassisResult Chassis_EnableHeadingHold(bool enable);
ChassisResult Chassis_Stop(void);
ChassisResult Chassis_EmergencyStop(void);
ChassisResult Chassis_ClearFault(void);
ChassisState Chassis_GetState(void);
ChassisFeedback Chassis_GetFeedback(void);
#endif
