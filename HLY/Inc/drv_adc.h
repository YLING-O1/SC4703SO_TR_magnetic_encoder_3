// Created by 34285 on 2026/9/16.
#ifndef SC4703SO_TR_MAGNETIC_ENCODER_3_DRV_ADC_H
#define SC4703SO_TR_MAGNETIC_ENCODER_3_DRV_ADC_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define DRV_ADC_CHANNEL_COUNT 3U
#define DRV_ADC_RAW_MAX 4095U
typedef enum {
    DRV_ADC_OK = 0,
    DRV_ADC_ERROR_PARAM = -1,
    DRV_ADC_ERROR_NOT_INITIALIZED = -2,
    DRV_ADC_ERROR_CALIBRATION_TIMEOUT = -3,
    DRV_ADC_ERROR_CONVERSION_TIMEOUT = -4
} drv_adc_status_t;

/* 系统时钟稳定后调用；72 MHz APB2 下 ADC=12 MHz。
 * 独占 ADC，配置 PA0/PA1/PA4 为模拟输入并校准 ADC。
 * 不依赖 SysTick、DMA 或中断；不要再把 PA0 初始化为评估板按键。
 */
drv_adc_status_t drv_adc_init(void);

/* 一次触发四槽插入序列（PA0 预转换、PA0、PA1、PA4），轮询 EOIC。
 * raw[0]=U1/ADC1/PA0/通道0；raw[1]=U2/ADC2/PA1/通道1；
 * raw[2]=U4/ADC3/PA4/通道4。三路依次采样，不是同步采样。
 * raw 必须可写入三个 uint16_t；仅整组成功才更新，失败保留原内容。
 * 28.5 周期采样时间需结合实际信号源阻抗验证；必要时加长。
 * 超时关闭 ADC，必须重新 drv_adc_init() 成功才能恢复。
 * 仅供单一调用方串行使用，不可从主循环/ISR/多任务并发调用。
 */
drv_adc_status_t drv_adc_read_three(uint16_t raw[DRV_ADC_CHANNEL_COUNT]);
#ifdef __cplusplus
}
#endif
#endif
