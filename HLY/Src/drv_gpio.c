//
// Created by 34285 on 2026/9/16.
//
#include "drv_gpio.h"
#include "gd32e23x.h"

void board_rcu_init(void)
{
    /* 1. 开启 GPIOA、GPIOB 时钟 */
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
}

void board_gpio_init(void)
{
    /* 2. 三路传感器：模拟输入，无上下拉 */
    gpio_mode_set(GPIOA,
                  GPIO_MODE_ANALOG,
                  GPIO_PUPD_NONE,
                  GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4);

    /* 3. RS485 方向控制：先设置输出锁存值，再切换模式 */
    gpio_bit_reset(GPIOB, GPIO_PIN_5);  /* DE=0、/RE=0：接收 */

    gpio_output_options_set(GPIOB,
                            GPIO_OTYPE_PP,
                            GPIO_OSPEED_2MHZ,
                            GPIO_PIN_5);

    gpio_mode_set(GPIOB,
                  GPIO_MODE_OUTPUT,
                  GPIO_PUPD_NONE,
                  GPIO_PIN_5);

    /* 4. USART0：PA9=TX，PA10=RX，均选择 AF1 */
    gpio_af_set(GPIOA,
                GPIO_AF_1,
                GPIO_PIN_9 | GPIO_PIN_10);

    gpio_output_options_set(GPIOA,
                            GPIO_OTYPE_PP,
                            GPIO_OSPEED_10MHZ,
                            GPIO_PIN_9 | GPIO_PIN_10);

    gpio_mode_set(GPIOA,
                  GPIO_MODE_AF,
                  GPIO_PUPD_PULLUP,
                  GPIO_PIN_9 | GPIO_PIN_10);

    /* 5. LED：暂以低电平作为初始值，不代表一定熄灭 */
    gpio_bit_reset(GPIOB, GPIO_PIN_4);

    gpio_output_options_set(GPIOB,
                            GPIO_OTYPE_PP,
                            GPIO_OSPEED_2MHZ,
                            GPIO_PIN_4);

    gpio_mode_set(GPIOB,
                  GPIO_MODE_OUTPUT,
                  GPIO_PUPD_NONE,
                  GPIO_PIN_4);
}

