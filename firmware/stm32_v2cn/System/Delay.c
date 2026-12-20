#include "Delay.h"

/*
 * ARMv7-M Cortex-M3 Hardware DWT Cycle Counter Registers (TRM Table 8-1):
 * Explicitly mapped so it compiles with 0 warnings on both CMSIS V1.30 and CMSIS V5,
 * and NEVER disturbs the 1000 Hz real-time SysTick PID scheduler!
 */
#define CM3_DEMCR_REG           (*((volatile uint32_t *)0xE000EDFCUL))
#define CM3_DEMCR_TRCENA_BIT    (1UL << 24U)
#define CM3_DWT_CTRL_REG        (*((volatile uint32_t *)0xE0001000UL))
#define CM3_DWT_CYCCNT_REG      (*((volatile uint32_t *)0xE0001004UL))
#define CM3_DWT_CYCCNTENA_BIT   (1UL << 0U)

void Delay_Init(void)
{
    CM3_DEMCR_REG |= CM3_DEMCR_TRCENA_BIT;
    CM3_DWT_CYCCNT_REG = 0U;
    CM3_DWT_CTRL_REG |= CM3_DWT_CYCCNTENA_BIT;
}

void Delay_us(uint32_t xus)
{
    uint32_t start_cycles = CM3_DWT_CYCCNT_REG;
    uint32_t wait_cycles = xus * (SystemCoreClock / 1000000U);
    while ((CM3_DWT_CYCCNT_REG - start_cycles) < wait_cycles)
    {
        __NOP();
    }
}

void Delay_ms(uint32_t xms)
{
    while (xms--)
    {
        Delay_us(1000U);
    }
}
