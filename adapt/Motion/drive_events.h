#ifndef DRIVE_EVENTS_H
#define DRIVE_EVENTS_H
#include "chassis_config.h"
#include "debug_config.h"

#if LOG_ENABLED && LOG_MOTION_ENABLE
#if LOG_MOTION_INFO
typedef enum { LOG_NATIVE, LOG_MM, LOG_VECTOR } LogUnits;
typedef struct { LogUnits units; float x, y, z; } LogInput;
#endif
typedef enum { DRIVE_READY, DRIVE_START, DRIVE_END, DRIVE_HOLD, DRIVE_CANCEL } DriveEventType;
typedef struct {
    DriveEventType type;
    uint32_t tick, id, session, elapsed;
    ChassisMode mode;
    ChassisState state;
    ChassisResult error;
#if LOG_MOTION_INFO
    LogInput input;
    int32_t forward, left;
    float yaw, turn;
    bool requested, active, paused, metric, imu;
#endif
} DriveEvent;

bool DriveEvents_Init(void);
bool DriveEvents_Take(DriveEvent *event);
uint32_t DriveEvents_Depth(void);
uint32_t DriveEvents_Drops(void);
void DriveEvents_End(uint32_t id, ChassisMode mode, ChassisState status, ChassisResult reason);
#else
#define DriveEvents_Init() true
#define DriveEvents_Drops() 0u
#define DriveEvents_End(...) ((void)0)
#endif

#if LOG_MOTION_INFO
DriveEvent DriveEvents_Current(void);
void DriveEvents_Start(uint32_t id, ChassisMode mode, const LogInput *input,
                       int32_t forward, int32_t left, float yaw, float turn, bool refresh);
void DriveEvents_Ready(bool metric, bool imu);
void DriveEvents_Cancel(uint32_t id, ChassisMode mode);
void DriveEvents_Hold(bool requested, bool active, bool suspended);
#else
#define DriveEvents_Start(...) ((void)0)
#define DriveEvents_Ready(...) ((void)0)
#define DriveEvents_Hold(...) ((void)0)
#endif
#endif
