#include "delay.h"
#include "sys.h"
#include "FreeRTOS.h"
#include "task.h"

static u32 cycles_per_us;
static volatile u32 boot_ticks;
extern void xPortSysTickHandler(void);

void SysTick_Handler(void)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        xPortSysTickHandler();
    }
    else
    {
        ++boot_ticks;
    }
}

u32 getSysTickCnt(void)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        return xTaskGetTickCount();
    }
    return boot_ticks;
}

void delay_init(u8 SYSCLK)
{
    u32 reload = ((u32)SYSCLK * 1000000UL) / configTICK_RATE_HZ;

    configASSERT(reload > 0 && reload <= 0x1000000UL);
    cycles_per_us = SYSCLK;
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK);
    SysTick->LOAD = reload - 1UL;
    SysTick->VAL = 0;
    SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

void delay_us(u32 nus)
{
    u32 ticks, previous, current, elapsed, period, chunk;

    if (nus == 0)
    {
        return;
    }
    configASSERT(cycles_per_us != 0);

    /* Bounded chunks prevent the microseconds-to-cycles multiply overflowing. */
    while (nus != 0)
    {
        chunk = (nus > 1000UL) ? 1000UL : nus;
        ticks = chunk * cycles_per_us;
        period = SysTick->LOAD + 1UL;
        previous = SysTick->VAL;
        elapsed = 0;
        while (elapsed < ticks)
        {
            current = SysTick->VAL;
            if (current <= previous)
            {
                elapsed += previous - current;
            }
            else
            {
                elapsed += previous + period - current;
            }
            previous = current;
        }
        nus -= chunk;
    }
}

void delay_ms(u32 nms)
{
    TickType_t ticks;

    if (nms == 0)
    {
        return;
    }

    /* Blocking RTOS APIs are forbidden in an ISR, a critical section, or
     * while the scheduler is suspended. Those contexts use the busy delay. */
    if (__get_IPSR() == 0 && __get_PRIMASK() == 0 && __get_BASEPRI() == 0 &&
        xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        ticks = pdMS_TO_TICKS(nms);
        if (ticks != 0)
        {
            vTaskDelay(ticks);
            nms -= (u32)(((uint64_t)ticks * 1000UL) / configTICK_RATE_HZ);
        }
    }
    delay_xms(nms);
}

void delay_xms(u32 nms)
{
    while (nms != 0)
    {
        delay_us(1000);
        --nms;
    }
}
