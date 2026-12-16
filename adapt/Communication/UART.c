#include "UART.h"
#include "zf_driver_uart.h"
#include "zf_common_fifo.h"
#include "zf_common_interrupt.h"

/*============================================================================
 * UART4 参数通信模块 - 独立于 UART1 Debug 接口
 *
 * UART1: Debug调试串口 (debug_init / printf), 用户不可直接操作
 * UART4: 参数通信串口 (本模块), 用于上位机参数收发
 *============================================================================*/

/*-------------------- 内部变量 --------------------*/
static uint8  uart4_rx_buffer[UART4_RX_BUF_SIZE]; // UART4 FIFO接收缓冲区

static fifo_struct uart4_fifo;   // UART4 FIFO结构体

/*-------------------- UART4 初始化 --------------------*/

/**
 * @brief  初始化UART4参数通信串口
 * @note   独立于debug_init(), 两者互不干扰, 初始化顺序不限
 */
void uart4_init(void)
{
    fifo_init(&uart4_fifo, FIFO_DATA_8BIT, uart4_rx_buffer, UART4_RX_BUF_SIZE); // 初始化FIFO挂载缓冲区
    uart_init(UART_4, 115200, UART4_TX_C16, UART4_RX_C17);                       // 配置UART4: 115200bps, TX=C16, RX=C17
    uart_rx_interrupt(UART_4, 1);                                                 // 开启UART4接收中断
    interrupt_set_priority(LPUART4_IRQn, 2);                                      // 设置中断优先级
}

/*-------------------- UART4 接收 --------------------*/

/**
 * @brief  UART4接收中断处理函数
 * @note   在isr.c的LPUART4_IRQHandler中调用
 *         仅处理UART4数据, 与UART1(LPUART1)的debug中断完全独立
 */
void uart4_rx_interrupt_handler(void)
{
    uint8 data;

    if (uart_query_byte(UART_4, &data))
    {
        fifo_write_buffer(&uart4_fifo, &data, 1); // 将接收字节写入FIFO
    }

}

/**
 * @brief  从UART4接收FIFO中获取数据
 * @param  buffer  存放接收数据的缓冲区
 * @param  len     需要读取的数据长度
 * @return 实际读取到的数据长度
 */
uint16 uart4_get_rx_data(uint8 *buffer, uint16 len)
{
    if (!buffer || !len) return 0;
    uint32 count = len;
    fifo_read_buffer(&uart4_fifo, buffer, &count, FIFO_READ_AND_CLEAN);
    return (uint16)count;
}

/**
 * @brief  从UART4接收FIFO中取出 1 字节
 */
uint8 uart4_read_byte(uint8 *out)
{
    if (fifo_used(&uart4_fifo) == 0)
    {
        return 0;
    }
    return (fifo_read_element(&uart4_fifo, out, FIFO_READ_AND_CLEAN) == FIFO_SUCCESS) ? 1 : 0;
}

/*-------------------- UART4 发送 --------------------*/

/**
 * @brief  通过UART4发送数据
 */
void uart4_send_data(const uint8 *data, uint16 len)
{
    uart_write_buffer(UART_4, (uint8 *)data, len);
}

uint16_t uart4_peek_data(uint8_t *buffer, uint16_t capacity)
{
    if (!buffer || !capacity) return 0;
    uint32_t count = fifo_used(&uart4_fifo);
    if (count > capacity) count = capacity;
    if (!count || fifo_read_buffer(&uart4_fifo, buffer, &count, FIFO_READ_ONLY) != FIFO_SUCCESS) return 0;
    return (uint16_t)count;
}

/**
 * @brief  清空UART4接收FIFO缓冲区
 */
void uart4_clear_rx_buffer(void)
{
    fifo_clear(&uart4_fifo);
}

/* UART1 调试输出，独立于 UART4 接收 FIFO。 */
bool Board_DebugSendText(const char *text)
{
    return text && printf("%s", text) >= 0;
}
