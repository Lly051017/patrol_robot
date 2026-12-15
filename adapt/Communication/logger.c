/* Delayed logging: only Wifi_Task may call the service and the transport. */
#define LOGGER_IMPLEMENTATION
#include "wifi.h"
#include "logger.h"
#include "task.h"
#include "chassis_internal.h"
#include "control_config.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#if LOG_ENABLED
#define UL(n) ((unsigned long)(n))
#define INFO LOG_LEVEL_INFO
#define WARN LOG_LEVEL_WARN
#define ERROR LOG_LEVEL_ERROR
#define DEBUG_LOG LOG_LEVEL_DEBUG
#define DRIVE_LOG (LOG_AT(LOG_LEVEL_DEBUG) && (LOG_MOTION_ENABLE || LOG_ENCODER_ENABLE || LOG_IMU_ENABLE))

static QueueHandle_t text_queue;
static volatile uint32_t text_drops, event_drops, truncated;
static uint32_t tx_failures;
static const char *const levels[] = {"", "ERROR", "WARN", "INFO", "DEBUG"};
#if LOG_MOTION_ENABLE
static const char *const modes[] = {"NONE", "VELOCITY", "POSITION", "ROTATE", "HEADING"};
static const char *const states[] = {"STARTING", "IDLE", "RUNNING", "COMPLETED", "ABORTED", "FAULT"};
static const char *const errors[] = {"OK", "NOT_READY", "BAD_ARGUMENT", "UNCALIBRATED",
    "NO_IMU", "NO_MEMORY", "STOP_PENDING", "FAULT_LATCHED", "TIMEOUT", "ESTOP"};
#endif

static void increment(volatile uint32_t *value)
{
    taskENTER_CRITICAL();
    ++*value;
    taskEXIT_CRITICAL();
}

static int tag_is(const char *a, const char *b)
{
    while (*a && *b) {
        if ((*a++ | 32) != (*b++ | 32)) return 0;
    }
    return *a == *b;
}

int Logger_TagEnabled(const char *tag)
{
    if (!tag || !*tag) return 0;
    if (tag_is(tag,"Boot")) return LOG_BOOT_ENABLE;
    if (tag_is(tag,"WiFi")) return LOG_WIFI_ENABLE;
    if (tag_is(tag,"IMU")) return LOG_IMU_ENABLE;
    if (tag_is(tag,"Encoder")) return LOG_ENCODER_ENABLE;
    if (tag_is(tag,"RTOS")) return LOG_RTOS_ENABLE;
    if (tag_is(tag,"Motion") || tag_is(tag,"Target") || tag_is(tag,"Reject") ||
        tag_is(tag,"Status") || tag_is(tag,"Drive")) return LOG_MOTION_ENABLE;
    return 1;
}

/* No transport errors feed back into the queue. A partial write may have
 * reached the UART: start the next record on a fresh line, never replay it. */
static void transmit(const char *line)
{
#if DEBUG_MODE == DEBUG_MODE_WIFI
    static bool resync;
    if (resync && wifi_send_string("\r\n")) { ++tx_failures; return; }
    resync = (wifi_send_string(line) != 0);
    if (resync) ++tx_failures;
#else
    if (printf("%s", line) < 0) ++tx_failures;
#endif
}

/* Split at record boundaries. Every fragment carries its own tag/tick/level.
 * The formatted payload has a separate finite bound for embedded stacks. */
static bool lines(bool direct, unsigned level, const char *tag, uint32_t tick, const char *body)
{
    char line[WIFI_LOG_MSG_SIZE] = {0};
    unsigned part = 0;
    while (*body) {
        while (*body == '\n' || *body == '\r') ++body;
        if (!*body) break;
        int n = snprintf(line, sizeof line, "[%.16s] t=%lu level=%s ", tag, UL(tick), levels[level]);
        if (n < 0 || (size_t)n + 26 >= sizeof line) { increment(&truncated); return false; }
        if (part++) n += snprintf(line+n, sizeof line-(size_t)n, "part=%u ", part);
        while (*body && *body != '\r' && *body != '\n' && (size_t)n < sizeof line-3)
            line[n++] = *body++;
        for (int i=0; i<n; ++i)
            if ((unsigned char)line[i] < 32 || (unsigned char)line[i] > 126) line[i] = '?';
        memcpy(line+n, "\r\n", 3);
        if (direct) transmit(line);
        else if (!text_queue || xQueueSend(text_queue, line, 0) != pdPASS) {
            increment(&text_drops);
            return false;
        }
    }
    return true;
}

#define BODY_SIZE (3 * WIFI_LOG_MSG_SIZE)
static bool format(char *body, bool direct, unsigned level, const char *tag, uint32_t tick,
                   const char *fmt, va_list args)
{
    if (!fmt || !tag || level < ERROR || level > LOG_LEVEL) return false;
    int n = vsnprintf(body, BODY_SIZE, fmt, args);
    if (n <= 0) return false;
    if ((size_t)n >= BODY_SIZE) {
        increment(&truncated);
        memcpy(body + BODY_SIZE - sizeof "\n[truncated]", "\n[truncated]", sizeof "\n[truncated]");
    }
    return lines(direct, level, tag, tick, body);
}

void Logger_Print(unsigned level, const char *tag, const char *fmt, ...)
{
    char body[BODY_SIZE];
    va_list args;
    va_start(args,fmt);
    (void)format(body,false,level,tag,xTaskGetTickCount(),fmt,args);
    va_end(args);
}

/* Consumer-only path: never put formatted events back into a full queue. */
static void emit(unsigned level, const char *tag, uint32_t tick, const char *fmt, ...)
{
    static char body[BODY_SIZE];
    va_list args;
    va_start(args,fmt);
    (void)format(body,true,level,tag,tick,fmt,args);
    va_end(args);
}

bool wifi_log_queue_init(void)
{
    if (!text_queue) text_queue = xQueueCreate(WIFI_LOG_QUEUE_LEN, WIFI_LOG_MSG_SIZE);
    return text_queue != NULL;
}
uint32 wifi_log_drop_count(void) { return text_drops; }
void wifi_log_enqueue(const char *msg)
{
#if LOG_AT(LOG_LEVEL_DEBUG)
    if (msg) (void)lines(false, DEBUG_LOG, "Debug", xTaskGetTickCount(), msg);
#else
    (void)msg;
#endif
}
uint8 wifi_printf(const char *fmt, ...)
{
#if LOG_AT(LOG_LEVEL_DEBUG)
    char body[BODY_SIZE];
    va_list args;
    va_start(args,fmt);
    bool ok = format(body,false,DEBUG_LOG,"Debug",xTaskGetTickCount(),fmt,args);
    va_end(args);
    return ok ? 0 : 1;
#else
    (void)fmt;
    return 0;
#endif
}
void wifi_log_flush(void)
{
    char line[WIFI_LOG_MSG_SIZE];
    for (unsigned i=0; text_queue && i<WIFI_LOG_QUEUE_LEN; ++i) {
        if (xQueueReceive(text_queue,line,0) != pdPASS) break;
        transmit(line);
    }
}

typedef struct { const char *tag, *message; unsigned level; float offset; } BootRecord;
static BootRecord boot[LOG_BOOT_CAPACITY];
static unsigned boot_count;
void Logger_BootRecord(unsigned level, const char *tag, const char *message, float offset)
{
    if (level > LOG_LEVEL || !Logger_TagEnabled(tag)) return;
    if (boot_count < LOG_BOOT_CAPACITY)
        boot[boot_count++] = (BootRecord){tag, message, level, offset};
    else ++text_drops; /* before scheduler, no other writers */
}

void Logger_Link(unsigned result)
{
#if LOG_WIFI_ENABLE && LOG_AT(LOG_LEVEL_WARN)
    static uint32_t attempts;
    static unsigned last_result;
    ++attempts;
    if (result != WIFI_INIT_AP_FAILED && (!last_result || last_result == WIFI_INIT_AP_FAILED))
        LOG_I("WiFi", "AP joined");
    if (result == WIFI_INIT_OK) {
        LOG_I("WiFi", "TCP ready attempts=%lu", UL(attempts));
    } else {
        /* Offline TCP cannot drain its queue. Keep one warning per stage;
         * serial can show ongoing retries at the health interval. */
        bool warn = last_result != result;
#if DEBUG_MODE == DEBUG_MODE_SERIAL
        static uint32_t last_warning;
        uint32_t now = xTaskGetTickCount();
        warn = warn || now-last_warning >= pdMS_TO_TICKS(DEBUG_HEALTH_MS);
        if (warn) last_warning = now;
#endif
        if (warn) {
            LOG_W("WiFi", "%s failed attempt=%lu retrying",
                  result == WIFI_INIT_AP_FAILED ? "Module/AP" : "TCP", UL(attempts));
        }
    }
    last_result = result;
#else
    (void)result;
#endif
}

#if LOG_MOTION_ENABLE
typedef enum { READY, START, END, HOLD, CANCEL } EventType;
typedef struct {
    EventType type;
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
} MotionEvent;
static QueueHandle_t events;
static void post(const MotionEvent *event)
{
    if (xQueueSend(events, event, 0) != pdPASS) ++event_drops;
}

#if LOG_MOTION_INFO
/* Motor_Task writes. Wifi_Task copies under a short critical section, then
 * formats after releasing it. A velocity stream keeps its original start. */
static MotionEvent current;
void Logger_Cancel(uint32_t id, ChassisMode mode)
{
    MotionEvent e = {.type=CANCEL, .tick=xTaskGetTickCount(), .id=id, .mode=mode};
    post(&e);
}
void Logger_Ready(bool metric, bool imu)
{
    MotionEvent e = {.type=READY, .tick=xTaskGetTickCount(), .metric=metric, .imu=imu};
    post(&e);
}
void Logger_Start(uint32_t id, ChassisMode mode, const LogInput *input,
                  int32_t forward, int32_t left, float yaw, float turn, bool refresh)
{
    if (!refresh) {
        current.tick = xTaskGetTickCount();
        current.session = id;
    }
    current.type = START;
    current.id = id;
    current.mode = mode;
    current.input = *input;
    current.forward = forward;
    current.left = left;
    current.yaw = yaw;
    current.turn = turn;
    if (!refresh) post(&current);
}
void Logger_Hold(bool requested, bool active, bool suspended)
{
    static unsigned previous = 1; /* default enabled, idle */
    bool paused = requested && suspended;
    unsigned bits = (unsigned)requested | ((unsigned)active<<1) | ((unsigned)paused<<2);
    if (bits == previous) return;
    previous = bits;
    MotionEvent e = {.type=HOLD, .tick=xTaskGetTickCount(), .id=current.id,
                     .requested=requested, .active=active, .paused=paused};
    post(&e);
}
#endif

void Logger_End(uint32_t id, ChassisMode mode, ChassisState state, ChassisResult reason)
{
#if !LOG_MOTION_INFO
    if (state != CHASSIS_FAULT) return;
#endif
    MotionEvent e = {.type=END, .tick=xTaskGetTickCount(), .id=id, .mode=mode,
                     .state=state, .error=reason, .session=id};
#if LOG_MOTION_INFO
    if (mode != CHASSIS_NONE) {
        e.elapsed = e.tick - current.tick;
        e.session = current.session;
    }
#endif
    post(&e);
}

#if LOG_MOTION_INFO
static void velocity_target(const MotionEvent *e, uint32_t tick, unsigned level)
{
    if (e->input.units == LOG_VECTOR)
        emit(level,"Target",tick,"id=%lu speed_mm_s=%.3g direction_deg=%.4g",UL(e->id),e->input.x,e->input.y);
    else
        emit(level,"Target",tick,"id=%lu vx=%.5g vy=%.5g wz=%.5g",UL(e->id),e->input.x,e->input.y,e->input.z);
}
static void start_record(const MotionEvent *e)
{
    emit(INFO,"Motion",e->tick,"id=%lu %s START",UL(e->id),modes[e->mode]);
    if (e->mode == CHASSIS_POSITION) {
        if (e->input.units == LOG_MM)
            emit(INFO,"Target",e->tick,"id=%lu x_mm=%.6g y_mm=%.6g",UL(e->id),e->input.x,e->input.y);
        long a = e->forward - e->left, b = e->forward + e->left;
        emit(INFO,"Target",e->tick,"id=%lu forward=%ld left=%ld",UL(e->id),(long)e->forward,(long)e->left);
        emit(INFO,"Target",e->tick,"id=%lu wheel=%ld,%ld,%ld,%ld",UL(e->id),a,b,b,a);
    } else if (e->mode == CHASSIS_VELOCITY) {
        velocity_target(e,e->tick,INFO);
    } else {
        emit(INFO,"Target",e->tick,"id=%lu yaw=%.2f target=%.2f delta=%.2f",UL(e->id),e->yaw,
             Mecanum_WrapDegrees(e->yaw + e->turn), e->turn);
    }
}
#endif

static void drain_events(void)
{
    MotionEvent e;
    for (unsigned i=0; i<LOG_EVENT_QUEUE_LEN && xQueueReceive(events,&e,0)==pdPASS; ++i) {
#if LOG_MOTION_INFO
        if (e.type == START) { start_record(&e); continue; }
        if (e.type == CANCEL) {
            emit(INFO,"Motion",e.tick,"id=%lu %s CANCELLED before start",UL(e.id),modes[e.mode]);
            continue;
        }
        if (e.type == READY) {
            emit(INFO,"Motion",e.tick,"IDLE metric=%u imu=%u",(unsigned)e.metric,(unsigned)e.imu);
            continue;
        }
        if (e.type == HOLD) {
            emit(INFO,"Motion",e.tick,"id=%lu hold=%s active=%u",UL(e.id),
                 e.paused ? "PAUSED" : e.requested ? "ON" : "OFF",(unsigned)e.active);
            continue;
        }
        if (e.state == CHASSIS_IDLE) {
            emit(INFO,"Motion",e.tick,"id=%lu Fault cleared IDLE",UL(e.id));
            continue;
        }
        emit(e.state == CHASSIS_FAULT ? ERROR : INFO,"Motion",e.tick,
             "id=%lu session=%lu %s %s elapsed=%lums error=%s",UL(e.id),UL(e.session),
             modes[e.mode],states[e.state],UL(e.elapsed),errors[e.error]);
#else
        emit(ERROR,"Motion",e.tick,"id=%lu %s %s error=%s",UL(e.id),modes[e.mode],states[e.state],errors[e.error]);
#endif
    }
}
#endif

#if DRIVE_LOG
static void drive_sample(void)
{
    taskENTER_CRITICAL();
    uint32_t now = xTaskGetTickCount();
    ChassisFeedback f = Chassis_GetFeedback();
#if LOG_MOTION_INFO
    MotionEvent command = current;
#endif
    taskEXIT_CRITICAL();
    if (f.state != CHASSIS_RUNNING) return;
#if LOG_MOTION_INFO
    if (command.id != f.command_id) return;
    emit(DEBUG_LOG,"Drive",now,"id=%lu session=%lu %s elapsed=%lums hold=%u",UL(f.command_id),
         UL(command.session), modes[f.mode], UL(now-command.tick), (unsigned)f.hold_active);
    if (f.mode == CHASSIS_VELOCITY) velocity_target(&command,now,DEBUG_LOG);
    if (f.velocity_valid)
        emit(DEBUG_LOG,"Drive",now,"id=%lu measured vx=%.5g vy=%.5g wz=%.5g",UL(f.command_id),
             f.measured.vx,f.measured.vy,f.measured.wz);
#endif
#if LOG_ENCODER_ENABLE
    emit(DEBUG_LOG,"Encoder",now,"id=%lu enc=%d,%d,%d,%d",UL(f.command_id),
         (int)f.wheel_delta[0],(int)f.wheel_delta[1],(int)f.wheel_delta[2],(int)f.wheel_delta[3]);
#endif
#if LOG_IMU_ENABLE
    if (f.imu_valid) emit(DEBUG_LOG,"IMU",now,"id=%lu yaw=%.2f",UL(f.command_id),f.yaw_deg);
    else emit(DEBUG_LOG,"IMU",now,"id=%lu yaw=unavailable",UL(f.command_id));
#endif
}
#endif

static void periodic(uint32_t now, const volatile AppDiagnostics *d)
{
#if DRIVE_LOG || (LOG_MOTION_ENABLE && LOG_AT(LOG_LEVEL_WARN))
    static uint32_t sampled;
    if (now-sampled >= pdMS_TO_TICKS(DEBUG_MOTION_MS)) {
        sampled = now;
#if LOG_MOTION_ENABLE && LOG_AT(LOG_LEVEL_WARN)
        static uint32_t previous;
        ChassisRejections r = Chassis_GetRejections();
        if (r.count != previous) {
            emit(WARN,"Reject",now,"count=%lu last=%s error=%s",UL(r.count-previous),modes[r.mode],errors[r.reason]);
            previous = r.count;
        }
#endif
#if DRIVE_LOG
        drive_sample();
#endif
    }
#endif
    static uint32_t health;
    if (now-health < pdMS_TO_TICKS(DEBUG_HEALTH_MS)) return;
    health = now;
#if LOG_AT(LOG_LEVEL_DEBUG) && LOG_MOTION_ENABLE
    ChassisFeedback f = Chassis_GetFeedback();
    emit(DEBUG_LOG,"Status",now,"id=%lu %s mode=%s error=%s",UL(f.command_id),states[f.state],modes[f.mode],errors[f.error]);
#endif
#if LOG_AT(LOG_LEVEL_DEBUG) && LOG_RTOS_ENABLE
    emit(DEBUG_LOG,"RTOS",now,"n=%lu dt=%lu max=%lu stack=%lu,%lu",UL(d->control_cycles),
         UL(d->last_period_ticks),UL(d->max_period_ticks),UL(d->control_stack_free_words),UL(d->telemetry_stack_free_words));
    emit(DEBUG_LOG,"RTOS",now,"heap=%lu min_heap=%lu events=%lu/%u text=%lu/%u",UL(d->free_heap_bytes),
         UL(d->min_heap_bytes),UL(d->event_depth),(unsigned)LOG_EVENT_QUEUE_LEN,
         UL(d->text_depth),(unsigned)WIFI_LOG_QUEUE_LEN);
    emit(DEBUG_LOG,"RTOS",now,"drops=%lu event_drop=%lu text_drop=%lu trunc=%lu tx_fail=%lu",UL(d->log_drops),
         UL(d->event_drops),UL(d->text_drops),UL(d->log_truncated),UL(d->tx_failures));
#endif
#if LOG_AT(LOG_LEVEL_WARN) && LOG_RTOS_ENABLE
    static uint32_t last_drops, last_trunc;
    if (d->log_drops != last_drops || d->log_truncated != last_trunc) {
        last_drops = d->log_drops;
        last_trunc = d->log_truncated;
        emit(WARN,"RTOS",now,"Log overflow drops=%lu trunc=%lu",UL(last_drops),UL(last_trunc));
    }
#endif
#if LOG_WIFI_ENABLE && DEBUG_MODE == DEBUG_MODE_WIFI
    static uint32_t reported;
    if (d->tx_failures != reported) {
        reported = d->tx_failures;
        emit(ERROR,"WiFi",now,"UART send failed tx_fail=%lu",UL(reported));
    }
#endif
    (void)d;
}

bool Logger_Init(void)
{
#if LOG_MOTION_ENABLE
    events = xQueueCreate(LOG_EVENT_QUEUE_LEN,sizeof(MotionEvent));
    if (!events) return false;
#endif
    return wifi_log_queue_init();
}

void Logger_Service(bool connected, volatile AppDiagnostics *d)
{
    d->text_depth = uxQueueMessagesWaiting(text_queue);
#if LOG_MOTION_ENABLE
    d->event_depth = uxQueueMessagesWaiting(events);
#endif
    d->event_drops = event_drops;
    d->text_drops = text_drops;
    d->log_drops = d->event_drops + d->text_drops;
    d->log_truncated = truncated;
    d->tx_failures = tx_failures;
#if DEBUG_MODE == DEBUG_MODE_WIFI
    if (!connected) return;
#else
    (void)connected;
#endif
    if (boot_count) {
        for (unsigned i=0; i<boot_count; ++i) {
            const BootRecord *r = &boot[i];
            emit(r->level,r->tag,0,r->message,r->offset);
        }
        boot_count = 0;
#if LOG_BOOT_ENABLE && LOG_AT(LOG_LEVEL_INFO)
        emit(INFO,"Boot",0,"Scheduler running PIT=%ums Control=%ums",(unsigned)ENCODER_WINDOW_MS,(unsigned)CONTROL_DELAY_MS);
#endif
    }
    wifi_log_flush();
#if LOG_MOTION_ENABLE
    drain_events();
#endif
    periodic(xTaskGetTickCount(),d);
    d->tx_failures = tx_failures;
}
#else
/* Legacy symbols remain linkable when logging is compiled out. */
bool wifi_log_queue_init(void) { return true; }
uint32 wifi_log_drop_count(void) { return 0; }
void wifi_log_enqueue(const char *msg) { (void)msg; }
void wifi_log_flush(void) { }
uint8 wifi_printf(const char *fmt, ...) { (void)fmt; return 0; }
#endif
