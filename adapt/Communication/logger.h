#ifndef CHASSIS_LOGGER_H
#define CHASSIS_LOGGER_H
#include "debug_config.h"
#include "chassis.h"
#include "App_FreeRTOS.h"

/* Pre-scheduler records reference static literals only. Never format here. */
#if LOG_ENABLED
bool Logger_Init(void);
void Logger_BootRecord(unsigned level, const char *tag, const char *message, float offset);
void Logger_Service(bool connected, volatile AppDiagnostics *stats);
void Logger_Link(unsigned result);
#define LOG_BOOT(message) do { if (LOG_BOOT_ENABLE && LOG_AT(LOG_LEVEL_INFO)) \
    Logger_BootRecord(LOG_LEVEL_INFO, "Boot", message, 0); } while (0)
#else
#define Logger_Init() true
#define Logger_Service(connected, stats) ((void)0)
#define Logger_Link(result) ((void)0)
#define LOG_BOOT(message) ((void)0)
#endif

/* Called only from Motor_Task, never formats or waits. */
#if LOG_ENABLED && LOG_MOTION_ENABLE
void Logger_End(uint32_t id, ChassisMode mode, ChassisState state, ChassisResult reason);
#else
#define Logger_End(...) ((void)0)
#endif
#if LOG_MOTION_INFO
typedef enum { LOG_NATIVE, LOG_MM, LOG_VECTOR } LogUnits;
typedef struct { LogUnits units; float x, y, z; } LogInput;
void Logger_Start(uint32_t id, ChassisMode mode, const LogInput *input,
                  int32_t forward, int32_t left, float yaw, float turn, bool refresh);
void Logger_Ready(bool metric, bool imu);
void Logger_Cancel(uint32_t id, ChassisMode mode);
void Logger_Hold(bool requested, bool active, bool suspended);
#else
#define Logger_Start(...) ((void)0)
#define Logger_Ready(...) ((void)0)
#define Logger_Hold(...) ((void)0)
#endif
#endif
