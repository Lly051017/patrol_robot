#ifndef DEBUG_CONFIG_H
#define DEBUG_CONFIG_H

/* 先解析 RT1064 寄存器声明，避免下方同名宏替换 SDK 的 DEBUG_MODE 字段。 */
#include "zf_common_typedef.h"

/* 调试打印模式：修改下方 DEBUG_MODE 一行后重新编译即可。
 * DEBUG_MODE_SERIAL  串口打印，使用 Debug UART1
 * DEBUG_MODE_WIFI    WiFi 打印，通过 TCP 透传至上位机（默认）
 * DEBUG_MODE_OFF     关闭日志打印，不关闭原有 WiFi 通信任务
 * 两种输出都由 Wifi_Task 异步发送，控制任务不直接打印。
 */
#define DEBUG_MODE_SERIAL   1
#define DEBUG_MODE_WIFI     2
#define DEBUG_MODE_OFF      0

/* ═══════════════════════════════════════════════════════════════
 *  <<< 在此修改当前调试模式 >>>
 * ═══════════════════════════════════════════════════════════════ */
#define DEBUG_MODE          DEBUG_MODE_WIFI
/* ═══════════════════════════════════════════════════════════════ */

/* 日志等级包含比所选等级更严重的消息。各模块 1 开启、0 关闭。 */
#define LOG_LEVEL_ERROR 1
#define LOG_LEVEL_WARN  2
#define LOG_LEVEL_INFO  3
#define LOG_LEVEL_DEBUG 4
#ifndef LOG_LEVEL
#define LOG_LEVEL LOG_LEVEL_DEBUG
#endif
#ifndef LOG_BOOT_ENABLE
#define LOG_BOOT_ENABLE    1
#endif
#ifndef LOG_WIFI_ENABLE
#define LOG_WIFI_ENABLE    1
#endif
#ifndef LOG_MOTION_ENABLE
#define LOG_MOTION_ENABLE  1
#endif
#ifndef LOG_IMU_ENABLE
#define LOG_IMU_ENABLE     1
#endif
#ifndef LOG_ENCODER_ENABLE
#define LOG_ENCODER_ENABLE 1
#endif
#ifndef LOG_RTOS_ENABLE
#define LOG_RTOS_ENABLE    1
#endif
/* 运动快照、拒绝汇总及系统健康报告的间隔（毫秒）。 */
#define DEBUG_MOTION_MS    500u
#define DEBUG_HEALTH_MS    5000u
#define LOG_EVENT_QUEUE_LEN 16
#define WIFI_LOG_QUEUE_LEN  16
#define WIFI_LOG_MSG_SIZE   128
#define LOG_BOOT_CAPACITY   24

#if DEBUG_MODE < DEBUG_MODE_OFF || DEBUG_MODE > DEBUG_MODE_WIFI || LOG_LEVEL < 1 || LOG_LEVEL > 4
#error Invalid logging configuration
#endif
#define LOG_ENABLED (DEBUG_MODE != DEBUG_MODE_OFF)
#define LOG_AT(level) (LOG_ENABLED && LOG_LEVEL >= (level))
#define LOG_MOTION_INFO (LOG_AT(LOG_LEVEL_INFO) && LOG_MOTION_ENABLE)

/* A disabled call never evaluates the payload, including expensive arguments. */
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
#endif
