#ifndef __UART_H__
#define __UART_H__

#include "zf_common_typedef.h"
#include "stdio.h"
#include "string.h"

/*============================================================================
 * UART4 参数通信接口 (独立于 UART1 Debug printf 接口)
 *
 * 用途区分:
 *   UART1 (LPUART1) - Debug调试串口, 由 debug_init() 初始化, printf 输出
 *   UART4 (LPUART4) - 参数通信串口, 由 uart4_init()  初始化, 上位机参数交互
 *
 * 硬件引脚: TX = C16, RX = C17, 波特率 = 115200
 *============================================================================*/

#define UART4_RX_BUF_SIZE 256

/*-------------------- UART4 初始化 --------------------*/

/**
 * @brief  初始化UART4参数通信串口
 * @note   配置TX=C16, RX=C17, 115200bps, 开启接收中断
 *         与 debug_init() 互不影响, 可任意顺序调用
 */
void uart4_init(void);

/*-------------------- UART4 接收 --------------------*/

/**
 * @brief  UART4接收中断处理函数 (供isr.c中LPUART4_IRQHandler调用)
 */
void uart4_rx_interrupt_handler(void);

/**
 * @brief  从UART4接收FIFO中获取数据
 * @param  buffer  存放接收数据的缓冲区
 * @param  len     需要读取的数据长度
 * @return 实际读取到的数据长度
 */
uint16 uart4_get_rx_data(uint8 *buffer, uint16 len);

/**
 * @brief  从UART4接收FIFO中取出 1 字节
 * @param  out  存放取出字节的指针
 * @return 1=取到一个字节 / 0=FIFO 为空
 */
uint8 uart4_read_byte(uint8 *out);

/*-------------------- UART4 发送 --------------------*/

/**
 * @brief  通过UART4发送数据
 * @param  data  待发送数据缓冲区
 * @param  len   数据长度
 */
void uart4_send_data(const uint8 *data, uint16 len);

uint16_t uart4_peek_data(uint8_t *buffer, uint16_t capacity);
void uart4_clear_rx_buffer(void);

/* 通过现有 printf 调试通道向 UART1 输出。 */
bool Board_DebugSendText(const char *text);
#endif
