#include "SysTick_Task.h"

SchedulerFlags_t g_Sched = {0U, 0U, false, false, false};

void SysTick_Task_Init(void)
{
    SysTick_Config(SystemCoreClock / 1000U);
}

uint32_t Millis(void)
{
    return g_Sched.millis;
}

void SysTick_Task_TickISR(void)
{
    uint32_t ms = ++g_Sched.millis;
    if (g_Sched.ticks_1khz < 10U) g_Sched.ticks_1khz++;
    if ((ms & 0x03U) == 0U) g_Sched.flag_250hz = true;
    if ((ms % 20U) == 0U)   g_Sched.flag_50hz  = true;
    if ((ms % 100U) == 0U)  g_Sched.flag_10hz  = true;
}
