#include "UART.h"
#include "zf_driver_uart.h"
#include "zf_common_fifo.h"
#include "zf_common_interrupt.h"
#include "stdarg.h"

/*============================================================================
 * UART4 参数通信模块 - 独立于 UART1 Debug 接口
 *
 * UART1: Debug调试串口 (debug_init / printf), 用户不可直接操作
 * UART4: 参数通信串口 (本模块), 用于上位机参数收发
 *============================================================================*/

/*-------------------- 内部变量 --------------------*/
static uint8  uart4_rx_buffer[UART4_RX_BUF_SIZE]; // UART4 FIFO接收缓冲区

static fifo_struct uart4_fifo;   // UART4 FIFO结构体

/*-------------------- 外部可访问变量 --------------------*/
float uart4_parameter[64];                    // 解析后的参数值数组

static uint8 fifo4_rx_buffer[UART4_RX_BUF_SIZE];    // FIFO读出缓冲区 (原始接收数据)
static uint32 fifo4_rx_index;                        // 缓冲区中有效数据长度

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
 * @brief  获取UART4接收FIFO中当前可用的数据长度
 */
uint32 uart4_get_rx_count(void)
{
    return fifo_used(&uart4_fifo);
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

/**
 * @brief  通过UART4发送字符串
 */
void uart4_send_string(const char *str)
{
    uart_write_buffer(UART_4, (uint8 *)str, (uint16)strlen(str));
}

/**
 * @brief  通过UART4格式化输出
 * @note   独立于debug printf, 数据通过UART4发送, 不影响UART1调试输出
 */
void uart4_printf(const char *fmt, ...)
{
    char buf[UART4_RX_BUF_SIZE];
    va_list args;

    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    uart_write_buffer(UART_4, (uint8 *)buf, (uint16)strlen(buf));
}

/*-------------------- UART4 数据处理 --------------------*/


/**
 * @brief  解析UART4接收到的逗号分隔浮点参数
 * @param  max_count  最大解析参数个数
 * @note   支持格式: "12.5,-3.7,0.0\n"
 *         解析结果存入 uart4_parameter[] 数组
 */
void uart4_parameter_analysis(uint16 max_count)
{
    if (max_count > 64) max_count = 64;
    fifo4_rx_index = fifo_used(&uart4_fifo);
    if (fifo4_rx_index == 0)
        return;

    fifo_read_buffer(&uart4_fifo, fifo4_rx_buffer, &fifo4_rx_index, FIFO_READ_ONLY);

    uint16 i = 0;                 // 参数索引
    uint32 j = 0;                 // 缓冲区遍历位置
    float temp_value = 0;         // 整数部分累加器
    float decimal_part = 0;       // 小数部分累加器
    uint8 has_decimal = 0;        // 小数点标志: 0=整数部分, 1=小数部分
    float decimal_divisor = 1.0f; // 小数部分除数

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
                fifo_clear(&uart4_fifo);
                break;
            }
        }
        uart4_parameter[i] = temp_value + decimal_part / decimal_divisor;
        // uart4_printf("uart4_parameter[%d] = %f\n", i, uart4_parameter[i]);

        if (j < fifo4_rx_index && (fifo4_rx_buffer[j] == '\n' || fifo4_rx_buffer[j] == '\r'))
        {
            fifo_clear(&uart4_fifo);
            break;
        }
        j++; // 跳过逗号
    }
}

/**
 * @brief  清空UART4接收FIFO缓冲区
 */
void uart4_clear_rx_buffer(void)
{
    fifo_clear(&uart4_fifo);
}
