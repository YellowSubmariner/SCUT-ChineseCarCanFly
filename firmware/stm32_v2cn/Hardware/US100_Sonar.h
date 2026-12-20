#ifndef __US100_SONAR_H
#define __US100_SONAR_H

#include "Board_Config_CN.h"

typedef struct {
    volatile uint16_t distance_mm;      /* Temp-compensated ultrasonic range (20..4500 mm) */
    volatile int8_t ambient_temp_c;     /* Built-in thermometer reading (deg C) */
    volatile bool valid;
} US100State_t;

extern US100State_t g_Sonar;

void US100_Sonar_Init(void);
void US100_Sonar_Trigger50Hz(void);
void US100_Sonar_RxISR(uint8_t rx_byte);

#endif /* __US100_SONAR_H */
