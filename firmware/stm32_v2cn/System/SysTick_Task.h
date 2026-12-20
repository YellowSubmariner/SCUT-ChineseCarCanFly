#ifndef __SYSTICK_TASK_H
#define __SYSTICK_TASK_H

#include "stm32f10x.h"
#include <stdbool.h>

typedef struct {
    volatile uint32_t millis;
    volatile uint8_t  ticks_1khz; /* Accumulating counter so 1kHz velocity loop NEVER drops a beat */
    volatile bool     flag_250hz; /* 4.0 ms: Ganwei 8-Ch Grayscale + Outer Line PD */
    volatile bool     flag_50hz;  /* 20 ms:  3x VL53L1X + US-100 + Micro-Sliced OLED */
    volatile bool     flag_10hz;  /* 100 ms: Non-blocking USART1 Telemetry */
} SchedulerFlags_t;

extern SchedulerFlags_t g_Sched;

void SysTick_Task_Init(void);
uint32_t Millis(void);
void SysTick_Task_TickISR(void);

#endif /* __SYSTICK_TASK_H */
