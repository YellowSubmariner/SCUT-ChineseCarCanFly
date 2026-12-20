#ifndef __I2C_DUALBUS_H
#define __I2C_DUALBUS_H

#include "Board_Config_CN.h"

/* Bus 0: 5V-FT I2C_A on PB12/PB13 (Ganwei V3 8-ch Grayscale, 5V 10k pullup jumper ON)
 * Bus 1: 3.3V  I2C_B on PA6/PA7   (3x VL53L1X ToF + 0.96" OLED SSD1306) */
#define I2C_BUS_GANWEI_5V   0U
#define I2C_BUS_SENSOR_3V3  1U

void I2C_DualBus_Init(void);
void I2C_Bus_Recover(uint8_t bus);

bool I2C_WriteBytes(uint8_t bus, uint8_t addr7, const uint8_t *buf, uint16_t len);
bool I2C_ReadBytes(uint8_t bus, uint8_t addr7, uint8_t *buf, uint16_t len);
bool I2C_WriteThenRead(uint8_t bus, uint8_t addr7, const uint8_t *tx, uint16_t tx_len,
                       uint8_t *rx, uint16_t rx_len);
bool I2C_Probe(uint8_t bus, uint8_t addr7);

#endif
