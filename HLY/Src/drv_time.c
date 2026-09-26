#include "drv_time.h"
#include "gd32e23x.h"

static volatile uint32_t timer_high;

bool drv_time_init(void)
{
    timer_parameter_struct timer;
    uint32_t pclk = rcu_clock_freq_get(CK_APB1);
    uint32_t hclk = rcu_clock_freq_get(CK_AHB);
    uint32_t timerclk = (pclk == hclk) ? pclk : 2U * pclk;
    if (timerclk < 1000000U || timerclk % 1000000U != 0U ||
        timerclk / 1000000U > 65536U) return false;

    nvic_irq_disable(TIMER13_IRQn);
    rcu_periph_clock_enable(RCU_TIMER13);
    timer_deinit(TIMER13);
    timer_struct_para_init(&timer);
    timer.prescaler = (uint16_t)(timerclk / 1000000U - 1U);
    timer.period = 65535U;
    timer_init(TIMER13, &timer);
    timer_high = 0U;
    timer_interrupt_flag_clear(TIMER13, TIMER_INT_FLAG_UP);
    NVIC_ClearPendingIRQ(TIMER13_IRQn);
    nvic_irq_enable(TIMER13_IRQn, 0U);
    timer_interrupt_enable(TIMER13, TIMER_INT_UP);
    timer_enable(TIMER13);
    return true;
}

void drv_time_irq_handler(void)
{
    if (timer_interrupt_flag_get(TIMER13, TIMER_INT_FLAG_UP) != RESET) {
        timer_interrupt_flag_clear(TIMER13, TIMER_INT_FLAG_UP);
        timer_high += 65536UL;
    }
}

uint32_t drv_time_micros(void)
{
    uint32_t mask = __get_PRIMASK(), high, low;
    __disable_irq();
    high = timer_high;
    low = timer_counter_read(TIMER13);
    /* 处理计数器已溢出、但 ISR 尚未执行的窗口。 */
    if (timer_interrupt_flag_get(TIMER13, TIMER_INT_FLAG_UP) != RESET) {
        high += 65536UL;
        low = timer_counter_read(TIMER13);
    }
    __set_PRIMASK(mask);
    return high + low;
}
