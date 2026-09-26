/*!
    \file    main.c
    \brief   led spark with systick, USART print and key example

    \version 2026-02-04, V2.5.0, firmware for GD32E23x
*/

/*
    Copyright (c) 2026, GigaDevice Semiconductor Inc.

    Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice, this
       list of conditions and the following disclaimer.
    2. Redistributions in binary form must reproduce the above copyright notice,
       this list of conditions and the following disclaimer in the documentation
       and/or other materials provided with the distribution.
    3. Neither the name of the copyright holder nor the names of its contributors
       may be used to endorse or promote products derived from this software without
       specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT,
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY
OF SUCH DAMAGE.
*/

#include "gd32e23x.h"
#include "main.h"
#include "systick.h"
#include "drv_gpio.h"
#include "drv_time.h"

/* 调试器中写 encoder_command；命令执行后自动清零，状态另行保存。
 * 1 开始校准，2 完成校准，3 当前置零，4 重建位置跟踪，
 * 5 重试 ADC 初始化并重建跟踪，6 应用 encoder_config 并重建跟踪。
 */
volatile uint32_t encoder_command;
volatile hall3_status_t encoder_status = HALL3_UNCALIBRATED;
volatile hall3_status_t encoder_command_status = HALL3_OK;
volatile drv_adc_status_t encoder_adc_status = DRV_ADC_ERROR_NOT_INITIALIZED;
volatile drv_rs485_status_t encoder_rs485_status = DRV_RS485_ERROR_NOT_INITIALIZED;
volatile bool encoder_sample_valid;
volatile bool encoder_hardware_ok;
volatile bool encoder_calibrating;
volatile uint32_t encoder_calibration_samples;
volatile uint16_t encoder_raw[3];
volatile hall3_result_t encoder_result; /* sample_valid=false 时是历史数据 */
volatile uint32_t encoder_processing_us;
hall3_config_t encoder_config;
static hall3_encoder_t encoder;
static hall3_cal_t calibration;

static void process_command(const uint16_t raw[3])
{
    /* 仅供已验证近似 120 度相位的磁路作初始调试；高精度使用参考角拟合。 */
    const float nominal_phases[3] = {0.0f, 120.0f, 240.0f};
    uint32_t command = encoder_command;
    encoder_command = 0U;
    switch (command) {
    case 0U: break;
    case 1U:
        hall3_cal_begin(&calibration);
        encoder_calibrating = true;
        encoder_calibration_samples = 0U;
        encoder_command_status = HALL3_OK;
        break;
    case 2U:
        if (!encoder_calibrating) {
            encoder_command_status = HALL3_BAD_CONFIG;
            break;
        }
        encoder_command_status = hall3_cal_finish(&calibration, nominal_phases, &encoder_config);
        if (encoder_command_status == HALL3_OK) {
            encoder_command_status = hall3_init(&encoder, &encoder_config);
            encoder_calibrating = false;
        }
        break;
    case 3U:
        encoder_command_status = encoder_calibrating ? HALL3_BAD_CONFIG : hall3_zero_here(&encoder, raw);
        if (encoder_command_status == HALL3_OK) encoder_config = encoder.cfg;
        break;
    case 4U:
        hall3_reset_tracking(&encoder);
        encoder_command_status = HALL3_OK;
        break;
    case 6U:
        encoder_command_status = hall3_init(&encoder, &encoder_config);
        if (encoder_command_status == HALL3_OK) encoder_calibrating = false;
        break;
    default: encoder_command_status = HALL3_BAD_CONFIG; break;
    }
}

int main(void)
{
    uint32_t last_sample;
    SystemCoreClockUpdate();
    board_rcu_init();
    board_gpio_init();
    systick_config();
    hall3_default_config(&encoder_config);
    /* 如有经实测确认的参数，在此加载，随后由 hall3_init 校验。
     * 例如 #include "calibration_fitted.h" 并调用
     * hall3_load_reference_cal(&encoder_config); */
    encoder_command_status = hall3_init(&encoder, &encoder_config);
    if (!drv_time_init()) {
        encoder_hardware_ok = false;
        while (1) __NOP();
    }
    encoder_adc_status = drv_adc_init();
    encoder_hardware_ok = (encoder_adc_status == DRV_ADC_OK);
    /* 沿用原工程 RS485 接口，默认处于接收态，不主动占用总线。 */
    encoder_rs485_status = drv_rs485_init(DRV_RS485_DEFAULT_BAUDRATE);
    last_sample = drv_time_micros();
    while (1) {
        uint32_t now = drv_time_micros(), timestamp;
        uint16_t raw[3];
        hall3_result_t result;
        unsigned i;
        if ((uint32_t)(now - last_sample) < 1000U) continue;
        last_sample = now; /* 遇到延迟不伪造补采样；转速使用真实时间差。 */
        encoder_sample_valid = false;
        if (encoder_command == 5U) {
            encoder_command = 0U;
            encoder_adc_status = drv_adc_init();
            encoder_hardware_ok = (encoder_adc_status == DRV_ADC_OK);
            hall3_reset_tracking(&encoder);
            /* 校准不能跨越采样故障，重新收集一整圈。 */
            encoder_calibrating = false;
            encoder_calibration_samples = 0U;
        }
        if (!encoder_hardware_ok) continue;
        timestamp = drv_time_micros();
        encoder_adc_status = drv_adc_read_three(raw);
        if (encoder_adc_status != DRV_ADC_OK) {
            encoder_hardware_ok = false;
            encoder_processing_us = drv_time_micros() - now;
            continue;
        }
        for (i = 0U; i < 3U; ++i) encoder_raw[i] = raw[i];
        process_command(raw);
        if (encoder_calibrating) {
            hall3_cal_add(&calibration, raw);
            encoder_calibration_samples = calibration.count;
            encoder_status = HALL3_UNCALIBRATED;
        } else {
            encoder_status = hall3_update(&encoder, raw, timestamp, &result);
            if (encoder_status == HALL3_OK) {
                encoder_result = result;
                encoder_sample_valid = true;
            }
        }
        encoder_processing_us = drv_time_micros() - now;
    }
}
