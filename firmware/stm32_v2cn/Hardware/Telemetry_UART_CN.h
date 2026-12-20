#ifndef __TELEMETRY_UART_CN_H
#define __TELEMETRY_UART_CN_H

#include "Board_Config_CN.h"

void Telemetry_UART_Init(void);
void Telemetry_UART_TxISR(void);
void Telemetry_SendFrame10Hz(void);
void HMI_Init(void);
void HMI_Beep(uint16_t duration_ms);
void HMI_Update10ms(void);
void HMI_UpdateOLED_Sliced50Hz(void);

#endif
