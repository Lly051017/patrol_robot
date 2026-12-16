#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H
#include <stdbool.h>
#include <stdint.h>

/* 底盘共享数据类型；驱动与 PID 不依赖接口层头文件。 */
/* 车体坐标：前方为 +x，左方为 +y，逆时针为 +wz；线速度单位为 mm/s。 */
typedef struct { float vx, vy, wz; } MecanumTwist;
typedef struct { float v[4]; } MecanumWheels; /* L1 L2 R1 R2 */
typedef struct {
    float wheelbase_mm, track_mm;
    float pulses_per_mm;  /* 为 0 时由有效轮径和车轮每转有效脉冲数计算 */
    float diameter_mm, pulses_per_wheel_rev;
    float max_wheel_mm_s;
    bool verified;
} MecanumCalibration;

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
    float yaw_deg;                    /* 范围 [-180,180]，仅在 imu_valid 为真时有效 */
    int16_t wheel_delta[4];           /* 按 L1、L2、R1、R2 排列，为最近一次 PIT 采样的脉冲数 */
    bool velocity_valid;
    MecanumWheels wheel_mm_s;         /* 仅在 velocity_valid 为真时有效 */
    MecanumTwist measured;            /* 由轮速解算，单位依次为 mm/s、mm/s、rad/s */
} ChassisFeedback;


#define CHASSIS_VELOCITY_TIMEOUT_MS 250u
#define CHASSIS_MOTION_TIMEOUT_MS 30000u
#define CHASSIS_CALIBRATION { \
    .wheelbase_mm = 0.0f, .track_mm = 0.0f, \
    .pulses_per_mm = 0.0f, \
    .diameter_mm = 61.0f, .pulses_per_wheel_rev = 4096.0f, \
    .max_wheel_mm_s = 9357.3f, .verified = false \
}
#endif
