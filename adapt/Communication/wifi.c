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
 *                  - IP/端口配置: wifi_config.h / zf_device_wifi_uart.h
 *
 *  @date           2026-05-24
 ********************************************************************************************************************/

#include "wifi.h"
#include "zf_common_headfile.h"
#include "zf_device_wifi_uart.h"
#include "wifi_config.h"
#include "FreeRTOS.h"
#include "task.h"

/* WiFi 任务每轮只尝试连接一次；重试 TCP 时不重复接入热点。 */
uint8_t WifiDriver_Connect(void)
{
    static bool joined;
    if (!joined) {
        vTaskDelay(pdMS_TO_TICKS(300));
        if (wifi_uart_init(WIFI_SSID, WIFI_PASSWORD, WIFI_UART_STATION)) return WIFI_INIT_AP_FAILED;
        joined = true;
    }
    if (!WIFI_UART_AUTO_CONNECT && wifi_uart_connect_tcp_servers(
            BOARD_WIFI_TARGET_IP, WIFI_UART_TARGET_PORT, WIFI_UART_SERIANET)) return WIFI_INIT_TCP_FAILED;
    return WIFI_INIT_OK;
}


uint32_t WifiDriver_Read(uint8_t *buffer, uint32_t capacity)
{
    if (!buffer || !capacity) return 0;
    return wifi_uart_read_buffer(buffer, capacity);
}

uint8_t WifiDriver_SendText(const char *text)
{
    if (!text) return 1;
    return wifi_uart_send_buffer((const uint8_t *)text, strlen(text)) != 0;
}
