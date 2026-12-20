#ifndef __POWER_ADC_H
#define __POWER_ADC_H

#include "Board_Config_CN.h"

extern float g_VbatVolts;

void Power_ADC_Init(void);
void Power_ADC_Update1kHz(void);

#endif
