// Created by 34285 on 2026/9/16.
// Encoder integration: four-slot inserted scan, bounded polling.
#include "drv_adc.h"
#include "gd32e23x.h"
#include <stddef.h>

/* 轮询次数不是微秒；与主频、优化等级和中断负载有关。 */
#define DRV_ADC_POLL_LIMIT   100000U
#define DRV_ADC_STARTUP_NOPS 72000U
#define DRV_ADC_SAMPLE_TIME ADC_SAMPLETIME_28POINT5
static uint8_t adc_initialized;

static drv_adc_status_t adc_wait_calibration(uint32_t mask)
{
    uint32_t remaining = DRV_ADC_POLL_LIMIT;
    while ((ADC_CTL1 & mask) != 0U) {
        if (remaining == 0U) return DRV_ADC_ERROR_CALIBRATION_TIMEOUT;
        --remaining;
    }
    return DRV_ADC_OK;
}

static void adc_stop_after_error(void)
{
    adc_disable();
    adc_flag_clear(ADC_FLAG_EOIC | ADC_FLAG_STIC);
    adc_initialized = 0U;
}

drv_adc_status_t drv_adc_init(void)
{
    drv_adc_status_t status;
    uint32_t count;
    adc_initialized = 0U;
    /* 本配置固定 ADC=APB2/6，ADC 时钟上限 14 MHz。 */
    if (rcu_clock_freq_get(CK_APB2) > 84000000U)
        return DRV_ADC_ERROR_PARAM;
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_ADC);
    adc_disable();
    adc_deinit();
    rcu_adc_clock_config(RCU_ADCCK_APB2_DIV6);
    gpio_mode_set(GPIOA, GPIO_MODE_ANALOG, GPIO_PUPD_NONE,
                  GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4);
    adc_resolution_config(ADC_RESOLUTION_12B);
    adc_data_alignment_config(ADC_DATAALIGN_RIGHT);
    adc_special_function_config(ADC_SCAN_MODE, ENABLE);
    adc_special_function_config(ADC_CONTINUOUS_MODE, DISABLE);
    adc_special_function_config(ADC_INSERTED_CHANNEL_AUTO, DISABLE);
    adc_dma_mode_disable();
    adc_external_trigger_config(ADC_REGULAR_CHANNEL, DISABLE);

    /* 四槽序列避免短插入序列的寄存器对齐歧义。
     * 槽0：PA0 预转换；槽1/2/3：PA0/PA1/PA4，有独立结果寄存器。
     * 三路依次转换，并非同时采样。 */
    adc_channel_length_config(ADC_INSERTED_CHANNEL, 4U);
    adc_inserted_channel_config(0U, ADC_CHANNEL_0, DRV_ADC_SAMPLE_TIME);
    adc_inserted_channel_config(1U, ADC_CHANNEL_0, DRV_ADC_SAMPLE_TIME);
    adc_inserted_channel_config(2U, ADC_CHANNEL_1, DRV_ADC_SAMPLE_TIME);
    adc_inserted_channel_config(3U, ADC_CHANNEL_4, DRV_ADC_SAMPLE_TIME);
    adc_inserted_channel_offset_config(ADC_INSERTED_CHANNEL_0, 0U);
    adc_inserted_channel_offset_config(ADC_INSERTED_CHANNEL_1, 0U);
    adc_inserted_channel_offset_config(ADC_INSERTED_CHANNEL_2, 0U);
    adc_inserted_channel_offset_config(ADC_INSERTED_CHANNEL_3, 0U);
    adc_external_trigger_source_config(ADC_INSERTED_CHANNEL,
                                       ADC_EXTTRIG_INSERTED_NONE);
    adc_external_trigger_config(ADC_INSERTED_CHANNEL, ENABLE);
    adc_enable();
    for (count = 0U; count < DRV_ADC_STARTUP_NOPS; ++count) __NOP();
    ADC_CTL1 |= ADC_CTL1_RSTCLB;
    status = adc_wait_calibration(ADC_CTL1_RSTCLB);
    if (status != DRV_ADC_OK) { adc_stop_after_error(); return status; }
    ADC_CTL1 |= ADC_CTL1_CLB;
    status = adc_wait_calibration(ADC_CTL1_CLB);
    if (status != DRV_ADC_OK) { adc_stop_after_error(); return status; }
    adc_flag_clear(ADC_FLAG_EOIC | ADC_FLAG_STIC);
    adc_initialized = 1U;
    return DRV_ADC_OK;
}

drv_adc_status_t drv_adc_read_three(uint16_t raw[DRV_ADC_CHANNEL_COUNT])
{
    uint16_t samples[DRV_ADC_CHANNEL_COUNT];
    uint32_t remaining = DRV_ADC_POLL_LIMIT, i;
    if (raw == NULL) return DRV_ADC_ERROR_PARAM;
    if (adc_initialized == 0U) return DRV_ADC_ERROR_NOT_INITIALIZED;
    adc_flag_clear(ADC_FLAG_EOIC | ADC_FLAG_STIC);
    adc_software_trigger_enable(ADC_INSERTED_CHANNEL);
    while (adc_flag_get(ADC_FLAG_EOIC) == RESET) {
        if (remaining == 0U) {
            adc_stop_after_error();
            return DRV_ADC_ERROR_CONVERSION_TIMEOUT;
        }
        --remaining;
    }
    samples[0] = (uint16_t)(adc_inserted_data_read(ADC_INSERTED_CHANNEL_1) & DRV_ADC_RAW_MAX);
    samples[1] = (uint16_t)(adc_inserted_data_read(ADC_INSERTED_CHANNEL_2) & DRV_ADC_RAW_MAX);
    samples[2] = (uint16_t)(adc_inserted_data_read(ADC_INSERTED_CHANNEL_3) & DRV_ADC_RAW_MAX);
    for (i = 0U; i < DRV_ADC_CHANNEL_COUNT; ++i) raw[i] = samples[i];
    return DRV_ADC_OK;
}
