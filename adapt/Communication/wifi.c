/*********************************************************************************************************************
 *  @file           wifi.c
 *  @brief          逐飞科技 WIFI-UART (WF6B21-UART) 模块驱动封装 源文件
 *
 *  @description    基于逐飞 zf_device_wifi_uart 底层驱动的二次封装，提供:
 *                  - WiFi 连接和 TCP 通道建立 (模块作为 TCP Client)
 *                  - 从上位机接收逗号分隔浮点数据帧 (如 "2.89,23.23,43.23,5756")
 *                  - 向上位机发送浮点数组或任意字符串
 *
 *  @protocol       TCP (传输控制协议)
 *                  与 UDP 的主要区别:
 *                  - TCP 是面向连接的, 发送前必须先建立连接 (三次握手)
 *                  - TCP 保证数据可靠按序到达, 丢包会自动重传
 *                  - 上位机必须先启动 TCP Server, 模块作为 Client 去连接
 *
 *  @note           与 SPI 版本的主要差异:
 *                  - 通信接口: SPI → UART (使用 AT 指令集配置模块)
 *                  - 底层驱动: zf_device_wifi_spi → zf_device_wifi_uart
 *                  - 中断处理: GPIO 中断 → LPUART8 中断 (调用 wireless_module_uart_handler)
 *                  - IP/端口配置: board_config.h / zf_device_wifi_uart.h
 *
 *  @date           2026-05-24
 ********************************************************************************************************************/

#include "wifi.h"
#include "zf_common_headfile.h"
#include "zf_device_wifi_uart.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board_config.h"
#include "task.h"

/*------------------------------------------------------------------------------------------------------------------
 *  全局变量
 *------------------------------------------------------------------------------------------------------------------*/

/** @brief 全局接收帧结构体, 调用 wifi_receive() 后结果自动存入此变量 */
wifi_frame_t wifi_rx_frame;


/*------------------------------------------------------------------------------------------------------------------
 *  私有变量
 *------------------------------------------------------------------------------------------------------------------*/

/** @brief WiFi UART 原始接收缓冲区 (模块内部使用, 外部不可直接访问) */
static uint8 wifi_rx_buffer[WIFI_RX_BUF_SIZE];

/*------------------------------------------------------------------------------------------------------------------
 *  函数实现
 *------------------------------------------------------------------------------------------------------------------*/

/* One attempt per telemetry iteration. A TCP retry need not rejoin the AP. */
uint8 wifi_module_init(void)
{
    static bool joined;
    if (!joined) {
        vTaskDelay(pdMS_TO_TICKS(300));
        if (wifi_uart_init(WIFI_SSID, WIFI_PASSWORD, WIFI_UART_STATION)) return WIFI_INIT_AP_FAILED;
        joined = true;
    }
    if (!WIFI_UART_AUTO_CONNECT && wifi_uart_connect_tcp_servers(
            BOARD_WIFI_TARGET_IP, WIFI_UART_TARGET_PORT, WIFI_UART_SERIANET)) return WIFI_INIT_TCP_FAILED;
    memset(&wifi_rx_frame, 0, sizeof(wifi_rx_frame));
    return 0;
}


/**
 * @brief   解析逗号分隔的浮点数字符串帧
 *
 * @details 将 "2.89,23.23,43.23,5756" 格式的字符串解析为浮点数数组
 *          处理流程:
 *          1. 参数有效性检查
 *          2. 拷贝到临时缓冲区 (避免修改原始字符串)
 *          3. 去除尾部的 '\r', '\n', 空格
 *          4. 以逗号 ',' 为分隔符, 逐个解析浮点数
 *          5. 将结果填入 frame 结构体
 *
 * @param   str     [in]  待解析的原始字符串
 *                  - 不可为 NULL
 *                  - 格式: 逗号分隔的数值, 如 "2.89,23.23,43.23,5756"
 *                  - 支持: 正数、负数、整数、小数 (如 "-1.5,0,100,3.14")
 *                  - 允许尾部有 '\r', '\n', 空格 (会自动去除)
 *                  - 最大长度: WIFI_RX_BUF_SIZE - 1 (默认 255 字节)
 *
 * @param   frame   [out] 解析结果输出到的结构体
 *                  - 不可为 NULL
 *                  - 成功: frame->data[] 按顺序存储浮点数,
 *                          frame->count = 解析到的个数,
 *                          frame->valid = 1
 *                  - 失败: frame->valid = 0, 其他字段不保证有效
 *
 * @return  uint8   解析结果
 *                  - 0: 成功 (解析到 >= 1 个浮点数)
 *                  - 1: 失败 (参数无效 / 输入为空 / 无法解析)
 *
 * @note    浮点数精度: 使用 atof() 转换, 精度约 6~7 位有效数字 (float)
 *          如果超过 WIFI_FLOAT_MAX_COUNT 个数值, 多余部分会被忽略
 *
 * @code
 *          // 示例: 手动解析一个字符串
 *          wifi_frame_t result;
 *          wifi_parse_frame("10.5,-3.14,0,255", &result);
 *          // result.data[0] = 10.5f
 *          // result.data[1] = -3.14f
 *          // result.data[2] = 0.0f
 *          // result.data[3] = 255.0f
 *          // result.count   = 4
 *          // result.valid   = 1
 * @endcode
 */
uint8 wifi_parse_frame(const char *str, wifi_frame_t *frame)
{
    char    buf[WIFI_RX_BUF_SIZE];  // 临时缓冲区, 避免修改原始字符串
    char   *token;                  // 当前分割出的子串指针
    char   *saveptr;                // strtok_r 内部状态指针
    uint8   idx = 0;                // 当前已解析的浮点数计数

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
    uint16 len = strlen(buf);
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
 *          2. 调用 wifi_uart_read_buffer() 通过 UART 读取模块透传的数据
 *          3. 如果收到数据, 自动调用 wifi_parse_frame() 解析
 *          4. 解析结果存入全局变量 wifi_rx_frame
 *
 * @param   void    无参数
 *
 * @return  uint32  本次接收到的原始字节数
 *                  - 0:  没有新数据
 *                  - >0: 收到的字节数, wifi_rx_frame 已更新
 *                  - 最大值: WIFI_RX_BUF_SIZE - 1 (默认 255)
 *
 * @note    非阻塞函数, 无数据时立即返回 0
 *          建议调用间隔: 10ms ~ 100ms
 *
 * @note    数据来源:
 *          UART 中断 → wifi_uart_callback() → FIFO → wifi_uart_read_buffer()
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
uint32 wifi_receive(void)
{
    uint32 len;

    /* 清空接收缓冲区 */
    memset(wifi_rx_buffer, 0, WIFI_RX_BUF_SIZE);

    /* 通过 UART FIFO 从 WiFi 模块读取数据 */
    len = wifi_uart_read_buffer(wifi_rx_buffer, WIFI_RX_BUF_SIZE - 1);

    if(len > 0)
    {
        /* 确保字符串以 '\0' 结尾 */
        wifi_rx_buffer[len] = '\0';

        /* 自动解析为浮点数帧, 结果存入 wifi_rx_frame */
        wifi_parse_frame((const char *)wifi_rx_buffer, &wifi_rx_frame);
    }

    return len;
}

/**
 * @brief   通过 WiFi (TCP 透传) 发送字符串到上位机
 *
 * @details 执行流程:
 *          1. 参数有效性检查
 *          2. 调用 wifi_uart_send_buffer() 将数据通过 UART 发送
 *          3. 在透传模式下, 数据直接通过 TCP 连接转发到上位机
 *
 * @param   str     [in] 要发送的 C 字符串 (以 '\0' 结尾)
 *                  - 不可为 NULL
 *                  - 可以包含任意可打印字符和控制字符 (\r, \n 等)
 *
 * @return  uint8   发送结果
 *                  - 0: 发送成功
 *                  - 1: 发送失败 (str 为 NULL, 或未建立 TCP 连接)
 *
 * @note    透传模式下 (WIFI_UART_SERIANET), 写入 UART 的数据会直接通过 TCP 流发出
 *          不需要像指令模式那样发送 AT+CIPSEND 封装
 *
 * @code
 *          // 发送简单消息
 *          wifi_send_string("Hello!\n");
 *
 *          // 发送带格式的调试信息
 *          char msg[128];
 *          snprintf(msg, sizeof(msg), "encoder=%d,speed=%.2f\n", enc_val, speed);
 *          wifi_send_string(msg);
 * @endcode
 */
uint8 wifi_send_string(const char *str)
{
    uint32 remain;

    /* 参数检查 */
    if(str == NULL)
    {
        return 1;
    }

    /* 通过 UART 透传模式发送数据, TCP 协议栈会自动将数据通过 TCP 连接发出 */
    remain = wifi_uart_send_buffer((const uint8 *)str, strlen(str));

    /* remain == 0 表示全部发送成功, >0 表示有 remain 字节未能发送 */
    return (remain == 0) ? 0 : 1;
}

/**
 * @brief   将浮点数数组格式化为逗号分隔字符串并通过 TCP 发送
 *
 * @details 执行流程:
 *          1. 参数有效性检查
 *          2. 将 data[0] ~ data[count-1] 格式化为 "%.2f,%.2f,...,%.2f\n"
 *          3. 调用 wifi_send_string() 通过 TCP 透传发送格式化后的字符串
 *
 *          格式化示例:
 *          - 输入: data = {2.89, 23.23, 43.23, 5756.0}, count = 4
 *          - 输出: "2.89,23.23,43.23,5756.00\n"
 *
 * @param   data    [in] float 数组指针
 *                  - 不可为 NULL
 *
 * @param   count   [in] 要发送的浮点数个数
 *                  - 取值范围: 1 ~ WIFI_FLOAT_MAX_COUNT (默认 1~10)
 *                  - 不可为 0
 *
 * @return  uint8   发送结果
 *                  - 0: 格式化并发送成功
 *                  - 1: 失败 (参数无效 / 发送出错)
 *
 * @note    每个浮点数保留 2 位小数 (%.2f 格式)
 *          数据之间用英文逗号 ',' 分隔, 末尾附加换行符 '\n'
 *
 * @code
 *          // 示例: 发送 PID 调试数据
 *          float pid[4] = {100.0f, 98.5f, 15.3f, 1.5f};
 *          wifi_send_floats(pid, 4);
 *          // 上位机收到: "100.00,98.50,15.30,1.50\n"
 * @endcode
 */
uint8 wifi_send_floats(const float *data, uint8 count)
{
    char    buf[WIFI_RX_BUF_SIZE];  // 格式化输出缓冲区
    uint16  offset = 0;             // 当前写入位置偏移量
    uint8   i;                      // 循环计数

    /* 参数检查 */
    if(data == NULL || count == 0)
    {
        return 1;
    }

    /* 逐个格式化浮点数, 用逗号分隔 */
    for(i = 0; i < count; i++)
    {
        /* 从第2个数开始, 在前面加逗号分隔符 */
        if(i > 0)
        {
            buf[offset++] = ',';
        }

        /* 将浮点数格式化为字符串, 保留2位小数 */
        offset += snprintf(buf + offset,                    // 写入位置
                           WIFI_RX_BUF_SIZE - offset,       // 剩余缓冲区大小
                           "%.2f",                          // 格式: 2位小数
                           data[i]);                        // 当前浮点数

        /* 防止缓冲区溢出 */
        if(offset >= WIFI_RX_BUF_SIZE - 2)
        {
            break;
        }
    }

    /* 末尾添加换行符, 方便上位机按行解析 */
    buf[offset++] = '\n';
    buf[offset]   = '\0';

    /* 调用字符串发送函数 (内部通过 TCP 透传发出) */
    return wifi_send_string(buf);
}
