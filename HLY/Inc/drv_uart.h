//
// Created by 34285 on 2026/9/16.
//

#ifndef SC4703SO_TR_MAGNETIC_ENCODER_3_DRV_UART_H
#define SC4703SO_TR_MAGNETIC_ENCODER_3_DRV_UART_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DRV_UART_DEFAULT_BAUDRATE    115200U
#define DRV_UART_DEFAULT_POLL_LIMIT  1000000U

typedef enum {
    DRV_UART_OK = 0,
    DRV_UART_ERROR_PARAM = -1,
    DRV_UART_ERROR_NOT_INITIALIZED = -2,
    DRV_UART_ERROR_TIMEOUT = -3,
    DRV_UART_ERROR_RX = -4
} drv_uart_status_t;

/*
 * USART0：PA9=TX、PA10=RX、AF1，8 数据位/无校验/1 停止位（8N1）。
 * 在系统时钟稳定后调用；自行配置 GPIOA、USART0 时钟和引脚。
 * 使用 APB2 时钟、16 倍过采样，无流控、无中断、无 DMA。
 * baudrate 可传 DRV_UART_DEFAULT_BAUDRATE；无法表示的分频返回参数错误。
 * 重新初始化会丢弃尚未处理的收发数据；正常情况下先等待发送完成。
 * 独占 USART0，不可再调用 gd_eval_com_init() 或混用原例程 printf 输出。
 * 不操作 PB5：RS485 方向控制和收发器使能延时由 drv_rs485 层负责。
 */
drv_uart_status_t drv_uart_init(uint32_t baudrate);

/* 立即关闭 USART0，可能截断正在发送的字节；不关闭共享 GPIOA 时钟。 */
void drv_uart_deinit(void);

/*
 * 以下接口仅供单一调用方使用，不可在任务/中断间并发调用。
 * poll_limit 是忙等待次数预算，不是毫秒，受主频、优化和中断影响。
 * 0 表示只检查当前状态、不等待；正常阻塞收发可用默认预算。
 */

/*
 * 发送 length 字节（支持二进制），并等待 TC，成功才表示最后的停止位已发完。
 * 整次调用共用一个等待预算（不是每字节重新计时）。
 * length=0 时不访问 data，初始化后可传 NULL，直接成功。
 * 超时可能已发送部分数据，且硬件仍在发送：不要直接重发整包或切换 RS485。
 * 应先 wait_tx_complete()；仍超时则由上层决定中止发送并恢复总线。
 */
drv_uart_status_t drv_uart_send(const uint8_t *data, uint32_t length,
                                uint32_t poll_limit);

/*
 * 接收一个字节，仅成功时更新 *data；data 不可为 NULL。
 * 无数据直到预算耗尽返回 TIMEOUT；校验/帧/噪声/溢出错误返回 RX。
 * 出错时丢弃当前接收数据并清除错误，上层应丢弃当前协议帧并重新同步。
 * 无软件接收缓冲区，必须及时调用；持续高速接收应后续升级为中断/DMA。
 */
drv_uart_status_t drv_uart_receive_byte(uint8_t *data, uint32_t poll_limit);

/* 等待 TC（不是 TBE），用于确认发送完成，包括处理上一次发送超时。 */
drv_uart_status_t drv_uart_wait_tx_complete(uint32_t poll_limit);

#ifdef __cplusplus
}
#endif

#endif //SC4703SO_TR_MAGNETIC_ENCODER_3_DRV_UART_H
