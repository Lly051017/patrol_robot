#ifndef APP_FREERTOS_H
#define APP_FREERTOS_H
#include <stdint.h>

typedef enum { APP_OK, APP_QUEUES, APP_TASKS, APP_SCHEDULER, APP_STACK, APP_HEAP } AppFailure;
typedef struct {
    uint32_t control_cycles, last_period_ticks, max_period_ticks;
    uint32_t control_stack_free_words, telemetry_stack_free_words;
    uint32_t min_heap_bytes, log_drops;
    AppFailure failure;
    uint32_t free_heap_bytes, event_depth, text_depth;
    uint32_t event_drops, text_drops, log_truncated, tx_failures;
} AppDiagnostics;

void APP_FreeRTOS_Start(void);
AppDiagnostics APP_GetDiagnostics(void);
#endif
