/* 异步日志模块：由 Wifi_Task 统一处理和发送。 */
#define LOGGER_IMPLEMENTATION
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
/* 先包含 SDK 寄存器声明，避免 DEBUG_MODE 宏与同名寄存器字段冲突。 */
#include "UART.h"
#include "wifi.h"
#include "logger.h"
#include "drive_control.h"
#include "mecanum_kinematics.h"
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
static volatile uint32_t text_drops, truncated;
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

/* 发送失败不重新入队。若部分数据已写入 UART，则在下一条日志前补换行，
 * 不重发上一条记录。 */
static void transmit(const char *line)
{
#if DEBUG_MODE == DEBUG_MODE_WIFI
    static bool resync;
    if (resync && WifiDriver_SendText("\r\n")) { ++tx_failures; return; }
    resync = (WifiDriver_SendText(line) != 0);
    if (resync) ++tx_failures;
#else
    if (!Board_DebugSendText(line)) ++tx_failures;
#endif
}

/* 长日志拆分为多条完整记录，每条都带有模块标签、时间戳和等级。
 * 格式化内容另设长度上限，避免过多占用任务栈。 */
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

/* 普通任务在本地格式化后投递文本；实际输出由 Wifi_Task 处理。 */
void Logger_Print(unsigned level, const char *tag, const char *fmt, ...)
{
    char body[BODY_SIZE];
    va_list args;
    va_start(args,fmt);
    (void)format(body,false,level,tag,xTaskGetTickCount(),fmt,args);
    va_end(args);
}

/* 仅由日志消费端调用，不把已格式化的事件重新写入满队列。 */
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
uint32_t wifi_log_drop_count(void) { return text_drops; }
void wifi_log_enqueue(const char *msg)
{
#if LOG_AT(LOG_LEVEL_DEBUG)
    if (msg) (void)lines(false, DEBUG_LOG, "Debug", xTaskGetTickCount(), msg);
#else
    (void)msg;
#endif
}
uint8_t wifi_printf(const char *fmt, ...)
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
    /* 每次最多取队列容量条记录，即使生产者持续写入也会结束本轮。 */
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
    else ++text_drops; /* 调度器启动前，没有其他任务写入 */
}

void Logger_Link(HostWifiResult result)
{
#if LOG_WIFI_ENABLE && LOG_AT(LOG_LEVEL_WARN)
    static uint32_t attempts;
    static unsigned last_result;
    ++attempts;
    if (result != HOST_WIFI_AP_FAILED && (!last_result || last_result == HOST_WIFI_AP_FAILED))
        LOG_I("WiFi", "AP joined");
    if (result == HOST_WIFI_OK) {
        LOG_I("WiFi", "TCP ready attempts=%lu", UL(attempts));
    } else {
        /* TCP 离线时无法发送队列内日志，每个阶段仅保留一次告警。
         * 串口模式可按健康状态输出周期提示持续重试。 */
        bool warn = last_result != result;
#if DEBUG_MODE == DEBUG_MODE_SERIAL
        static uint32_t last_warning;
        uint32_t now = xTaskGetTickCount();
        warn = warn || now-last_warning >= pdMS_TO_TICKS(DEBUG_HEALTH_MS);
        if (warn) last_warning = now;
#endif
        if (warn) {
            LOG_W("WiFi", "%s failed attempt=%lu retrying",
                  result == HOST_WIFI_AP_FAILED ? "Module/AP" : "TCP", UL(attempts));
        }
    }
    last_result = result;
#else
    (void)result;
#endif
}

#if LOG_MOTION_ENABLE
#if LOG_MOTION_INFO
static void velocity_target(const DriveEvent *e, uint32_t tick, unsigned level)
{
    if (e->input.units == LOG_VECTOR)
        emit(level,"Target",tick,"id=%lu speed_mm_s=%.3g direction_deg=%.4g",UL(e->id),e->input.x,e->input.y);
    else
        emit(level,"Target",tick,"id=%lu vx=%.5g vy=%.5g wz=%.5g",UL(e->id),e->input.x,e->input.y,e->input.z);
}
static void start_record(const DriveEvent *e)
{
    emit(INFO,"Motion",e->tick,"id=%lu %s START",UL(e->id),modes[e->mode]);
    if (e->mode == CHASSIS_POSITION) {
        if (e->input.units == LOG_MM)
            emit(INFO,"Target",e->tick,"id=%lu x_mm=%.6g y_mm=%.6g",UL(e->id),e->input.x,e->input.y);
        int32_t wheel[4];
        Mecanum_PulseTargets(e->forward, e->left, 0, wheel);
        emit(INFO,"Target",e->tick,"id=%lu forward=%ld left=%ld",UL(e->id),(long)e->forward,(long)e->left);
        emit(INFO,"Target",e->tick,"id=%lu wheel=%ld,%ld,%ld,%ld",UL(e->id),(long)wheel[0],(long)wheel[1],(long)wheel[2],(long)wheel[3]);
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
    DriveEvent e;
    for (unsigned i=0; i<LOG_EVENT_QUEUE_LEN && DriveEvents_Take(&e); ++i) {
#if LOG_MOTION_INFO
        if (e.type == DRIVE_START) { start_record(&e); continue; }
        if (e.type == DRIVE_CANCEL) {
            emit(INFO,"Motion",e.tick,"id=%lu %s CANCELLED before start",UL(e.id),modes[e.mode]);
            continue;
        }
        if (e.type == DRIVE_READY) {
            emit(INFO,"Motion",e.tick,"IDLE metric=%u imu=%u",(unsigned)e.metric,(unsigned)e.imu);
            continue;
        }
        if (e.type == DRIVE_HOLD) {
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
    ChassisFeedback f = Drive_GetFeedback();
#if LOG_MOTION_INFO
    DriveEvent command = DriveEvents_Current();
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
        ChassisRejections r = Drive_GetRejections();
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
    ChassisFeedback f = Drive_GetFeedback();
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
    return DriveEvents_Init() && wifi_log_queue_init();
}

void Logger_Service(bool connected, volatile AppDiagnostics *d)
{
    /* 先采样队列占用和丢弃计数，TCP 离线时保留有限的待发送记录。 */
    d->text_depth = uxQueueMessagesWaiting(text_queue);
#if LOG_MOTION_ENABLE
    d->event_depth = DriveEvents_Depth();
#endif
    d->event_drops = DriveEvents_Drops();
    d->text_drops = text_drops;
    d->log_drops = d->event_drops + d->text_drops;
    d->log_truncated = truncated;
    d->tx_failures = tx_failures;
#if DEBUG_MODE == DEBUG_MODE_WIFI
    if (!connected) return;
#else
    (void)connected;
#endif
    /* 首次可发送时先补发调度器启动前缓存的记录。 */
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
/* 编译关闭日志后，仍保留原接口符号供链接。 */
bool wifi_log_queue_init(void) { return true; }
uint32_t wifi_log_drop_count(void) { return 0; }
void wifi_log_enqueue(const char *msg) { (void)msg; }
void wifi_log_flush(void) { }
uint8_t wifi_printf(const char *fmt, ...) { (void)fmt; return 0; }
#endif
