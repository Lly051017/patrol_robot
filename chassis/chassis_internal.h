#ifndef CHASSIS_INTERNAL_H
#define CHASSIS_INTERNAL_H
#include "chassis.h"

/* Cumulative diagnostics, not the execution status of the active command. */
typedef struct {
    uint32_t count;
    ChassisMode mode;
    ChassisResult reason;
} ChassisRejections;
ChassisRejections Chassis_GetRejections(void);

/* Only Motor_Task calls these, after the original startup delay. */
void Chassis_ControlReady(void);
void Chassis_ControlStep(void);
#endif
