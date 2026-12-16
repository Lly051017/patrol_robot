#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "drive_events.h"

#if LOG_ENABLED && LOG_MOTION_ENABLE
static QueueHandle_t events;
static volatile uint32_t eventDrops;
/* 结构化事件零等待入队；队满时丢弃本条并计数，不拖慢控制任务。 */
static void post(const DriveEvent *event)
{
    if (xQueueSend(events, event, 0) != pdPASS) ++eventDrops;
}

#if LOG_MOTION_INFO
/* Motor_Task 写入数据，Wifi_Task 在短临界区内复制数据，退出后再格式化。
 * 连续刷新速度指令时保留第一次启动的时刻。 */
static DriveEvent current;

DriveEvent DriveEvents_Current(void)
{
    /* 在读取反馈快照的同一临界区内取走数据。 */
    return current;
}
void DriveEvents_Cancel(uint32_t id, ChassisMode mode)
{
    DriveEvent e = {.type=DRIVE_CANCEL, .tick=xTaskGetTickCount(), .id=id, .mode=mode};
    post(&e);
}
void DriveEvents_Ready(bool metric, bool imu)
{
    DriveEvent e = {.type=DRIVE_READY, .tick=xTaskGetTickCount(), .metric=metric, .imu=imu};
    post(&e);
}
void DriveEvents_Start(uint32_t id, ChassisMode mode, const LogInput *input,
                  int32_t forward, int32_t left, float yaw, float turn, bool refresh)
{
    if (!refresh)
    {
        current.tick = xTaskGetTickCount();
        current.session = id;
    }
    current.type = DRIVE_START;
    current.id = id;
    current.mode = mode;
    current.input = *input;
    current.forward = forward;
    current.left = left;
    current.yaw = yaw;
    current.turn = turn;
    /* 速度刷新更新快照，但不重复记录运动开始事件。 */
    if (!refresh) post(&current);
}
void DriveEvents_Hold(bool requested, bool active, bool suspended)
{
    static unsigned previous = 1; /* 默认开启，当前未介入 */
    bool paused = requested && suspended;
    unsigned bits = (unsigned)requested | ((unsigned)active<<1) | ((unsigned)paused<<2);
    if (bits == previous) return;
    previous = bits;
    DriveEvent e = {.type=DRIVE_HOLD, .tick=xTaskGetTickCount(), .id=current.id,
                     .requested=requested, .active=active, .paused=paused};
    post(&e);
}
#endif

void DriveEvents_End(uint32_t id, ChassisMode mode, ChassisState state, ChassisResult reason)
{
#if !LOG_MOTION_INFO
    if (state != CHASSIS_FAULT) return;
#endif
    DriveEvent e = {.type=DRIVE_END, .tick=xTaskGetTickCount(), .id=id, .mode=mode,
                     .state=state, .error=reason, .session=id};
#if LOG_MOTION_INFO
    if (mode != CHASSIS_NONE)
    {
        e.elapsed = e.tick - current.tick;
        e.session = current.session;
    }
#endif
    post(&e);
}


bool DriveEvents_Init(void)
{
    if (!events) events = xQueueCreate(LOG_EVENT_QUEUE_LEN, sizeof(DriveEvent));
    return events != NULL;
}

bool DriveEvents_Take(DriveEvent *event)
{
    return xQueueReceive(events, event, 0) == pdPASS;
}

uint32_t DriveEvents_Depth(void)
{
    return uxQueueMessagesWaiting(events);
}

uint32_t DriveEvents_Drops(void)
{
    return eventDrops;
}
#endif
