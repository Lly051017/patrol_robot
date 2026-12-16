#ifndef CHASSIS_LOGGER_H
#define CHASSIS_LOGGER_H
#include "debug_config.h"
#include "chassis.h"
#include "host_io.h"

/* 关闭日志时不计算日志参数，避免产生额外开销。 */
#if LOG_ENABLED
int Logger_TagEnabled(const char *tag);
void Logger_Print(unsigned level, const char *tag, const char *fmt, ...);
#define LOG_WRITE(level, tag, ...) do { \
    const char *const log_tag_ = (tag); \
    if (Logger_TagEnabled(log_tag_)) Logger_Print(level, log_tag_, __VA_ARGS__); \
} while (0)
#define LOG_E(tag, ...) LOG_WRITE(LOG_LEVEL_ERROR, tag, __VA_ARGS__)
#else
#define LOG_E(...) ((void)0)
#endif
#if LOG_AT(LOG_LEVEL_WARN)
#define LOG_W(tag, ...) LOG_WRITE(LOG_LEVEL_WARN, tag, __VA_ARGS__)
#else
#define LOG_W(...) ((void)0)
#endif
#if LOG_AT(LOG_LEVEL_INFO)
#define LOG_I(tag, ...) LOG_WRITE(LOG_LEVEL_INFO, tag, __VA_ARGS__)
#else
#define LOG_I(...) ((void)0)
#endif
#if LOG_AT(LOG_LEVEL_DEBUG)
#define LOG_D(tag, ...) LOG_WRITE(LOG_LEVEL_DEBUG, tag, __VA_ARGS__)
#else
#define LOG_D(...) ((void)0)
#endif
#define DEBUG_PRINTF(...) LOG_D("Debug", __VA_ARGS__)

/* 调度器启动前只记录静态字符串，不在此阶段格式化。 */
#if LOG_ENABLED
bool Logger_Init(void);
void Logger_BootRecord(unsigned level, const char *tag, const char *message, float offset);
void Logger_Service(bool connected, volatile AppDiagnostics *stats);
void Logger_Link(HostWifiResult result);
#define LOG_BOOT(message) do { if (LOG_BOOT_ENABLE && LOG_AT(LOG_LEVEL_INFO)) \
    Logger_BootRecord(LOG_LEVEL_INFO, "Boot", message, 0); } while (0)
#else
#define Logger_Init() true
#define Logger_Service(connected, stats) ((void)0)
#define Logger_Link(result) ((void)0)
#define LOG_BOOT(message) ((void)0)
#endif


/* 兼容原文本日志接口，使用配置的输出通道并按 DEBUG 等级过滤。 */
uint8_t wifi_printf(const char *fmt, ...);
#if !LOG_AT(LOG_LEVEL_DEBUG) && !defined(LOGGER_IMPLEMENTATION)
#define wifi_printf(...) ((uint8_t)0)
#endif
#endif
