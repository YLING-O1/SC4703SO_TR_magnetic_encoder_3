//
// Created by 34285 on 2026/9/16.
//

#ifndef SC4703SO_TR_MAGNETIC_ENCODER_3_DRV_RS485_H
#define SC4703SO_TR_MAGNETIC_ENCODER_3_DRV_RS485_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DRV_RS485_DEFAULT_BAUDRATE    115200U
#define DRV_RS485_DEFAULT_POLL_LIMIT  1000000U

typedef enum {
    DRV_RS485_OK = 0,
    DRV_RS485_ERROR_PARAM = -1,
    DRV_RS485_ERROR_NOT_INITIALIZED = -2,
    DRV_RS485_ERROR_TIMEOUT = -3,
    DRV_RS485_ERROR_RX = -4,
    DRV_RS485_ERROR_TX_ABORTED = -5
} drv_rs485_status_t;

/*
 * 本板接线：USART0 PA9/PA10，PB5 同时控制收发器 DE 与 /RE。
 * PB5=0 接收（驱动器关闭），PB5=1 发送（接收器关闭）。
 * 系统时钟稳定后调用；内部配置 PB5 并调用 drv_uart_init(baudrate)，8N1。
 * 默认使用 115200；初始化成功后处于接收状态。失败时也保持 PB5=0。
 * 无须单独调用 drv_uart_init()，不依赖 SysTick、DMA 或中断。
 * 重新初始化会丢弃收发中的数据；总线空闲时调用。
 * 本层独占 UART：不要直接混用 drv_uart_*、评估板 printf 或再配置 PB5。
 */
drv_rs485_status_t drv_rs485_init(uint32_t baudrate);

/* 释放总线并关闭 UART；主动中止时可能截断当前帧，不代表正常发送完成。 */
void drv_rs485_deinit(void);

/*
 * 自动完成：切发送 -> 使能等待 -> 发送 -> 等待 TC -> 切回接收。
 * length=0 为无操作，初始化后允许 data=NULL；非空数据必须有 length 字节。
 * poll_limit 是整包 UART 发送的轮询次数预算，不是毫秒。
 * 默认使用 DRV_RS485_DEFAULT_POLL_LIMIT，0 不等待 UART 就绪。
 * 超时后额外用一次固定预算等待 UART 排空，因此总耗时不只 poll_limit。
 * TIMEOUT：可能只发送了部分帧，但已确认 TC 并回到接收状态，可以继续使用。
 * TX_ABORTED：排空也失败，已释放总线、关闭 UART，必须重新初始化。
 * 两种错误都不能假定对端收到完整帧，不会自动重发。
 * 所有已初始化的发送路径返回前均恢复 PB5=0；不自动清空已有接收数据。
 */
drv_rs485_status_t drv_rs485_send(const uint8_t *data, uint32_t length,
                                  uint32_t poll_limit);

/*
 * 接收一个字节：仅成功时更新 *data；data 不可为 NULL。
 * poll_limit 为轮询次数；0 可用于主循环非阻塞检查（无数据返回 TIMEOUT）。
 * RX 表示帧/噪声/校验/溢出错误，应由上层丢弃当前帧并重新同步。
 * 无软件接收缓冲；需及时读取，持续高速接收应升级为中断/DMA。
 * 仅供单一调用方串行使用，不可在主循环、ISR 或多个任务间并发调用。
 * 本层不实现总线仲裁、地址、CRC、Modbus 或协议帧间隔。
 */
drv_rs485_status_t drv_rs485_receive_byte(uint8_t *data, uint32_t poll_limit);

#ifdef __cplusplus
}
#endif

#endif //SC4703SO_TR_MAGNETIC_ENCODER_3_DRV_RS485_H
