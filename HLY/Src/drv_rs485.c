//
// Created by 34285 on 2026/9/16.
//

#include "drv_rs485.h"
#include "drv_uart.h"
#include "gd32e23x.h"
#include <stddef.h>

#define DRV_RS485_DIR_PORT           GPIOB
#define DRV_RS485_DIR_PIN            GPIO_PIN_5
#define DRV_RS485_DIR_GUARD_NOPS      720U
#define DRV_RS485_TX_DRAIN_POLL_LIMIT DRV_UART_DEFAULT_POLL_LIMIT

static uint8_t rs485_initialized = 0U;
static uint8_t direction_configured = 0U;

/*
 * 为外部收发器切换留裕量，不依赖系统滴答。
 * CPU 不超过 72 MHz 时，720 次 NOP 至少约 10 us；循环/中断会增加耗时。
 * 不是精确微秒定时。当前轮询版本用于低速联调，高速通信需实测切换时序。
 */
static void rs485_direction_delay(void)
{
    uint32_t i;

    for (i = 0U; i < DRV_RS485_DIR_GUARD_NOPS; ++i) {
        __NOP();
    }
}

static void rs485_enter_receive(void)
{
    gpio_bit_reset(DRV_RS485_DIR_PORT, DRV_RS485_DIR_PIN);
    rs485_direction_delay();
}

static drv_rs485_status_t rs485_uart_status(drv_uart_status_t status)
{
    switch (status) {
    case DRV_UART_OK:
        return DRV_RS485_OK;
    case DRV_UART_ERROR_PARAM:
        return DRV_RS485_ERROR_PARAM;
    case DRV_UART_ERROR_NOT_INITIALIZED:
        return DRV_RS485_ERROR_NOT_INITIALIZED;
    case DRV_UART_ERROR_TIMEOUT:
        return DRV_RS485_ERROR_TIMEOUT;
    case DRV_UART_ERROR_RX:
        return DRV_RS485_ERROR_RX;
    default:
        /* 未知底层错误不视为成功，要求上层重新初始化。 */
        return DRV_RS485_ERROR_NOT_INITIALIZED;
    }
}

drv_rs485_status_t drv_rs485_init(uint32_t baudrate)
{
    drv_uart_status_t status;

    rs485_initialized = 0U;
    rcu_periph_clock_enable(RCU_GPIOB);

    /* 先预置低电平，再切成输出，避免上电初始化时误占用总线。 */
    gpio_bit_reset(DRV_RS485_DIR_PORT, DRV_RS485_DIR_PIN);
    gpio_output_options_set(DRV_RS485_DIR_PORT, GPIO_OTYPE_PP,
                            GPIO_OSPEED_2MHZ, DRV_RS485_DIR_PIN);
    gpio_mode_set(DRV_RS485_DIR_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE,
                  DRV_RS485_DIR_PIN);
    direction_configured = 1U;
    rs485_direction_delay();

    /* 先释放外部驱动，再关闭/复位 UART，避免复位 UART 时扰动总线。 */
    drv_uart_deinit();
    status = drv_uart_init(baudrate);
    if (status != DRV_UART_OK) {
        return rs485_uart_status(status);
    }

    rs485_initialized = 1U;
    return DRV_RS485_OK;
}

void drv_rs485_deinit(void)
{
    /* 从未初始化时不碰 UART，避免关闭其他代码使用的外设。 */
    if (direction_configured != 0U) {
        rs485_enter_receive();
        drv_uart_deinit();
    }
    rs485_initialized = 0U;
}

drv_rs485_status_t drv_rs485_send(const uint8_t *data, uint32_t length,
                                  uint32_t poll_limit)
{
    drv_uart_status_t status;

    /* 参数检查放在切换方向之前；空包不会占用总线。 */
    if ((data == NULL) && (length != 0U)) {
        return DRV_RS485_ERROR_PARAM;
    }
    if (rs485_initialized == 0U) {
        return DRV_RS485_ERROR_NOT_INITIALIZED;
    }
    if (length == 0U) {
        return DRV_RS485_OK;
    }

    gpio_bit_set(DRV_RS485_DIR_PORT, DRV_RS485_DIR_PIN);
    rs485_direction_delay();
    status = drv_uart_send(data, length, poll_limit);

    if (status == DRV_UART_ERROR_TIMEOUT) {
        /* 可能还有字节正在移出，不能直接拉低 DE 截断最后的停止位。 */
        if (drv_uart_wait_tx_complete(DRV_RS485_TX_DRAIN_POLL_LIMIT)
            != DRV_UART_OK) {
            /* 故障兜底：主动中止帧，确保不会持续占用共享总线。 */
            rs485_enter_receive();
            drv_uart_deinit();
            rs485_initialized = 0U;
            return DRV_RS485_ERROR_TX_ABORTED;
        }
        /* 即使已排空，原发送可能只完成部分数据，仍报告超时。 */
    }

    /* UART 返回 OK 时已等到 TC；超时时也已在上面确认排空。 */
    rs485_enter_receive();
    if (status == DRV_UART_ERROR_NOT_INITIALIZED) {
        rs485_initialized = 0U;
    }
    return rs485_uart_status(status);
}

drv_rs485_status_t drv_rs485_receive_byte(uint8_t *data, uint32_t poll_limit)
{
    drv_uart_status_t status;

    if (data == NULL) {
        return DRV_RS485_ERROR_PARAM;
    }
    if (rs485_initialized == 0U) {
        return DRV_RS485_ERROR_NOT_INITIALIZED;
    }

    /* 初始化和发送返回时都已处于接收状态，不重复切换或清空接收寄存器。 */
    status = drv_uart_receive_byte(data, poll_limit);
    if (status == DRV_UART_ERROR_NOT_INITIALIZED) {
        rs485_initialized = 0U;
    }
    return rs485_uart_status(status);
}
