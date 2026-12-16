#include "host_frames.h"
#include "host_io.h"
#include "UART.h"
#include "wifi.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 关闭固件日志时，上位机收发接口仍可使用。 */
HostWifiResult Host_WifiConnect(void)
{
    switch (WifiDriver_Connect())
    {
    case WIFI_INIT_OK: return HOST_WIFI_OK;
    case WIFI_INIT_TCP_FAILED: return HOST_WIFI_TCP_FAILED;
    default: return HOST_WIFI_AP_FAILED;
    }
}

void Host_UartWrite(const uint8_t *data, uint16_t size)
{
    if (data && size) uart4_send_data(data, size);
}

/* 上位机可选帧处理接口，不在任务循环中自动调用。 */
#define WIFI_RX_BUF_SIZE 256
#define HOST_UART4_FRAME_BUF_SIZE 256
wifi_frame_t wifi_rx_frame;
float uart4_parameter[64];
static uint8_t wifi_rx_buffer[WIFI_RX_BUF_SIZE];
static uint8_t fifo4_rx_buffer[HOST_UART4_FRAME_BUF_SIZE];

uint8_t wifi_parse_frame(const char *str, wifi_frame_t *frame)
{
    char    buf[WIFI_RX_BUF_SIZE];  // 临时缓冲区, 避免修改原始字符串
    char   *token;                  // 当前分割出的子串指针
    char   *saveptr;                // strtok_r 内部状态指针
    uint8_t   idx = 0;                // 当前已解析的浮点数计数

    /* 参数有效性检查 */
    if(str == NULL || frame == NULL || strlen(str) == 0)
    {
        if(frame != NULL)
        {
            frame->valid = 0;
        }
        return 1;
    }

    /* 拷贝到临时缓冲区 */
    strncpy(buf, str, WIFI_RX_BUF_SIZE - 1);
    buf[WIFI_RX_BUF_SIZE - 1] = '\0';

    /* 去除尾部的回车、换行、空格 */
    uint16_t len = strlen(buf);
    while(len > 0 && (buf[len - 1] == '\r' || buf[len - 1] == '\n' || buf[len - 1] == ' '))
    {
        buf[--len] = '\0';
    }

    if(len == 0)
    {
        frame->valid = 0;
        return 1;
    }

    /* 以逗号为分隔符逐个解析浮点数 */
    token = strtok_r(buf, ",", &saveptr);
    while(token != NULL && idx < WIFI_FLOAT_MAX_COUNT)
    {
        frame->data[idx] = (float)atof(token);     // 将字符串转换为 float
        idx++;
        token = strtok_r(NULL, ",", &saveptr);      // 继续解析下一个
    }

    /* 填写解析结果 */
    frame->count = idx;
    frame->valid = (idx > 0) ? 1 : 0;

    return (idx > 0) ? 0 : 1;
}

/**
 * @brief   从 WiFi 模块接收数据并自动解析
 *
 * @details 执行流程:
 *          1. 清空接收缓冲区
 *          2. 调用 WifiDriver_Read() 通过 UART 读取模块透传的数据
 *          3. 如果收到数据, 自动调用 wifi_parse_frame() 解析
 *          4. 解析结果存入全局变量 wifi_rx_frame
 *
 * @param   void    无参数
 *
 * @return  uint32_t  本次接收到的原始字节数
 *                  - 0:  没有新数据
 *                  - >0: 收到的字节数, wifi_rx_frame 已更新
 *                  - 最大值: WIFI_RX_BUF_SIZE - 1 (默认 255)
 *
 * @note    非阻塞函数, 无数据时立即返回 0
 *          建议调用间隔: 10ms ~ 100ms
 *
 * @note    数据来源:
 *          UART 中断 → wifi_uart_callback() → FIFO → WifiDriver_Read()
 *          需要确保 isr.c 的 LPUART8_IRQHandler 中已调用 wireless_module_uart_handler()
 *
 * @code
 *          // 典型用法: 在循环中轮询接收
 *          while(1)
 *          {
 *              if(wifi_receive() > 0 && wifi_rx_frame.valid)
 *              {
 *                  float kp = wifi_rx_frame.data[0];
 *                  float ki = wifi_rx_frame.data[1];
 *                  float kd = wifi_rx_frame.data[2];
 *              }
 *              vTaskDelay(pdMS_TO_TICKS(50));
 *          }
 * @endcode
 */
uint32_t wifi_receive(void)
{
    uint32_t len;

    /* 清空接收缓冲区 */
    memset(wifi_rx_buffer, 0, WIFI_RX_BUF_SIZE);

    /* 通过 UART FIFO 从 WiFi 模块读取数据 */
    len = WifiDriver_Read(wifi_rx_buffer, WIFI_RX_BUF_SIZE - 1);

    if(len > 0)
    {
        /* 确保字符串以 '\0' 结尾 */
        wifi_rx_buffer[len] = '\0';

        /* 自动解析为浮点数帧, 结果存入 wifi_rx_frame */
        wifi_parse_frame((const char *)wifi_rx_buffer, &wifi_rx_frame);
    }

    return len;
}


uint8_t wifi_send_floats(const float *data, uint8_t count)
{
    char buffer[WIFI_RX_BUF_SIZE];
    size_t offset = 0;
    if (!data || !count || count > WIFI_FLOAT_MAX_COUNT) return 1;

    for (unsigned i = 0; i < count; ++i)
    {
        /* 在 snprintf 的字符串结束符之后预留一个字节，以便添加换行。 */
        size_t capacity = sizeof(buffer) - offset - 1;
        int written = snprintf(buffer + offset, capacity, "%s%.2f", i ? "," : "", data[i]);
        if (written < 0 || (size_t)written >= capacity) return 1;
        offset += (size_t)written;
    }
    buffer[offset++] = '\n';
    buffer[offset] = '\0';
    return WifiDriver_SendText(buffer);
}

void uart4_printf(const char *fmt, ...)
{
    if (!fmt) return;
    char buffer[UART4_RX_BUF_SIZE];
    va_list args;
    va_start(args, fmt);
    int written = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    if (written < 0 || (size_t)written >= sizeof(buffer)) return;
    Host_UartWrite((const uint8_t *)buffer, (uint16_t)written);
}

/*-------------------- UART4 数据处理 --------------------*/


/**
 * @brief  解析UART4接收到的逗号分隔浮点参数
 * @param  max_count  最大解析参数个数
 * @note   支持格式: "12.5,-3.7,0.0\n"
 *         解析结果存入 uart4_parameter[] 数组
 */
void uart4_parameter_analysis(uint16_t max_count)
{
    if (max_count > 64) max_count = 64;
    /* 先查看 FIFO 而不取走字节；沿用原逻辑，遇到回车或换行后清空。 */
    uint32_t fifo4_rx_index = uart4_peek_data(fifo4_rx_buffer, sizeof(fifo4_rx_buffer));
    if (fifo4_rx_index == 0) return;

    uint16_t i = 0;                 // 参数索引
    uint32_t j = 0;                 // 缓冲区遍历位置
    float temp_value = 0;         // 整数部分累加器
    float decimal_part = 0;       // 小数部分累加器
    uint8_t has_decimal = 0;        // 小数点标志: 0=整数部分, 1=小数部分
    float decimal_divisor = 1.0f; // 小数部分除数

    /* 按逗号分隔各参数；原累加逻辑只处理数字与小数点，不解析正负号。 */
    for (i = 0; i < max_count && j < fifo4_rx_index; i++)
    {
        temp_value = 0;
        decimal_part = 0;
        has_decimal = 0;
        decimal_divisor = 1.0f;

        for (; j < fifo4_rx_index && fifo4_rx_buffer[j] != ','; j++)
        {
            if (fifo4_rx_buffer[j] == '.')
            {
                has_decimal = 1;
                continue;
            }

            if (fifo4_rx_buffer[j] >= '0' && fifo4_rx_buffer[j] <= '9')
            {
                if (has_decimal)
                {
                    decimal_part = decimal_part * 10 + (fifo4_rx_buffer[j] - '0');
                    decimal_divisor *= 10.0f;
                }
                else
                {
                    temp_value = temp_value * 10 + (fifo4_rx_buffer[j] - '0');
                }
            }
            else if (fifo4_rx_buffer[j] == '\n' || fifo4_rx_buffer[j] == '\r')
            {
                uart4_clear_rx_buffer();
                break;
            }
        }
        uart4_parameter[i] = temp_value + decimal_part / decimal_divisor;
        // uart4_printf("uart4_parameter[%d] = %f\n", i, uart4_parameter[i]);

        if (j < fifo4_rx_index && (fifo4_rx_buffer[j] == '\n' || fifo4_rx_buffer[j] == '\r'))
        {
            uart4_clear_rx_buffer();
            break;
        }
        j++; // 跳过逗号
    }
}
