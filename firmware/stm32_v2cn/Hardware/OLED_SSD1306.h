#ifndef __OLED_SSD1306_H
#define __OLED_SSD1306_H

#include "Board_Config_CN.h"

#define OLED_I2C_ADDR7  0x3CU

void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowString(uint8_t page, uint8_t col, const char *str);

#endif
