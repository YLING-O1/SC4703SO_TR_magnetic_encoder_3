#ifndef DRV_TIME_H
#define DRV_TIME_H
#include <stdbool.h>
#include <stdint.h>

/* 独占 TIMER13，1 MHz 计数，溢出中断扩展为 32 位微秒。
 * 系统时钟稳定后初始化；运行中不要修改 APB1 时钟。
 * 不得屏蔽/阻塞该中断超过 65.536 ms，否则会丢失溢出计数。
 * 返回值约 71.6 分钟回绕；时间差用 uint32_t 无符号减法。
 */
bool drv_time_init(void);
uint32_t drv_time_micros(void);
void drv_time_irq_handler(void);
#endif
