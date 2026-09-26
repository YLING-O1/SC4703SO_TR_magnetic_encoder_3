//
// Created by 34285 on 2026/9/16.
//

#include "drv_uart.h"
#include "gd32e23x.h"
#include <stddef.h>

#define DRV_UART_RX_ERRORS (USART_STAT_PERR | USART_STAT_FERR | \
                            USART_STAT_NERR | USART_STAT_ORERR)

static uint8_t uart_initialized = 0U;

/* 每次先读取硬件状态，预算为 0 时也允许已就绪的操作立即完成。 */
static drv_uart_status_t uart_wait_flag(usart_flag_enum flag,
                                       uint32_t *remaining)
{
    while (usart_flag_get(USART0, flag) == RESET) {
        if (*remaining == 0U) {
            return DRV_UART_ERROR_TIMEOUT;
        }
        --(*remaining);
    }
    return DRV_UART_OK;
}

drv_uart_status_t drv_uart_init(uint32_t baudrate)
{
    uint32_t peripheral_clock = rcu_clock_freq_get(CK_APB2);
    uint32_t divider;
    uint32_t remaining = DRV_UART_DEFAULT_POLL_LIMIT;
    drv_uart_status_t status;

    /* 先校验参数，非法参数不破坏已工作的 UART，也避免除零。 */
    if ((baudrate == 0U) || (peripheral_clock == 0U) ||
        (baudrate > peripheral_clock / 16U)) {
        return DRV_UART_ERROR_PARAM;
    }
    divider = (peripheral_clock + baudrate / 2U) / baudrate;
    if ((divider < 16U) || (divider > 0xFFFFU)) {
        return DRV_UART_ERROR_PARAM;
    }

    uart_initialized = 0U;
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_USART0);
    usart_disable(USART0);
    usart_deinit(USART0);
    rcu_usart_clock_config(RCU_USART0SRC_CKAPB2);

    gpio_af_set(GPIOA, GPIO_AF_1, GPIO_PIN_9 | GPIO_PIN_10);
    gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_10MHZ,
                            GPIO_PIN_9 | GPIO_PIN_10);
    gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_PULLUP,
                  GPIO_PIN_9 | GPIO_PIN_10);

    usart_oversample_config(USART0, USART_OVSMOD_16);
    usart_baudrate_set(USART0, baudrate);
    usart_word_length_set(USART0, USART_WL_8BIT);
    usart_parity_config(USART0, USART_PM_NONE);
    usart_stop_bit_set(USART0, USART_STB_1BIT);
    usart_data_first_config(USART0, USART_MSBF_LSB);
    usart_hardware_flow_rts_config(USART0, USART_RTS_DISABLE);
    usart_hardware_flow_cts_config(USART0, USART_CTS_DISABLE);

    /* RS485 芯片外部完成半双工；MCU 仍使用独立的 TX/RX 两根线。 */
    usart_halfduplex_disable(USART0);
    usart_rs485_driver_disable(USART0);
    usart_dma_transmit_config(USART0, USART_DENT_DISABLE);
    usart_dma_receive_config(USART0, USART_DENR_DISABLE);
    usart_receive_fifo_disable(USART0);
    usart_overrun_enable(USART0);
    usart_transmit_config(USART0, USART_TRANSMIT_ENABLE);
    usart_receive_config(USART0, USART_RECEIVE_ENABLE);
    usart_enable(USART0);

    /* 确认收发器已被硬件使能，避免初始化失败却继续收发。 */
    status = uart_wait_flag(USART_FLAG_TEA, &remaining);
    if (status == DRV_UART_OK) {
        status = uart_wait_flag(USART_FLAG_REA, &remaining);
    }
    if (status != DRV_UART_OK) {
        usart_disable(USART0);
        return status;
    }

    uart_initialized = 1U;
    return DRV_UART_OK;
}

void drv_uart_deinit(void)
{
    if (uart_initialized != 0U) {
        usart_disable(USART0);
        usart_deinit(USART0);
    }
    uart_initialized = 0U;
}

drv_uart_status_t drv_uart_send(const uint8_t *data, uint32_t length,
                                uint32_t poll_limit)
{
    uint32_t i;
    drv_uart_status_t status;

    if ((data == NULL) && (length != 0U)) {
        return DRV_UART_ERROR_PARAM;
    }
    if (uart_initialized == 0U) {
        return DRV_UART_ERROR_NOT_INITIALIZED;
    }
    if (length == 0U) {
        return DRV_UART_OK;
    }

    for (i = 0U; i < length; ++i) {
        status = uart_wait_flag(USART_FLAG_TBE, &poll_limit);
        if (status != DRV_UART_OK) {
            return status;
        }
        /* 每次写 TDATA 前清除旧 TC；最后一次等待对应本次传输。 */
        USART_INTC(USART0) = USART_INTC_TCC;
        usart_data_transmit(USART0, data[i]);
    }

    /* TBE 只代表数据寄存器空，TC 才代表移位寄存器也发送完成。 */
    return uart_wait_flag(USART_FLAG_TC, &poll_limit);
}

drv_uart_status_t drv_uart_receive_byte(uint8_t *data, uint32_t poll_limit)
{
    uint32_t flags;

    if (data == NULL) {
        return DRV_UART_ERROR_PARAM;
    }
    if (uart_initialized == 0U) {
        return DRV_UART_ERROR_NOT_INITIALIZED;
    }

    for (;;) {
        flags = USART_STAT(USART0);
        if ((flags & DRV_UART_RX_ERRORS) != 0U) {
            /* 丢弃可疑字节；不是 STM32F1 的读 SR/DR 清错方式。 */
            usart_command_enable(USART0, USART_CMD_RXFCMD);
            /* STAT 的四个错误位与 INTC 的对应清除位位置相同，写 1 清除。 */
            USART_INTC(USART0) = flags & DRV_UART_RX_ERRORS;
            return DRV_UART_ERROR_RX;
        }
        if ((flags & USART_STAT_RBNE) != 0U) {
            *data = (uint8_t)usart_data_receive(USART0);
            return DRV_UART_OK;
        }
        if (poll_limit == 0U) {
            return DRV_UART_ERROR_TIMEOUT;
        }
        --poll_limit;
    }
}

drv_uart_status_t drv_uart_wait_tx_complete(uint32_t poll_limit)
{
    if (uart_initialized == 0U) {
        return DRV_UART_ERROR_NOT_INITIALIZED;
    }
    return uart_wait_flag(USART_FLAG_TC, &poll_limit);
}
