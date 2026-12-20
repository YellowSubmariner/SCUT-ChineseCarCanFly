#ifndef __VL53L1X_TRIBUS_CN_H
#define __VL53L1X_TRIBUS_CN_H

#include "Board_Config_CN.h"

#define VL53L1X_ADDR_DEFAULT    0x29U
#define VL53L1X_ADDR_LEFT       0x30U
#define VL53L1X_ADDR_CENTER     0x31U
#define VL53L1X_ADDR_RIGHT      0x32U

typedef struct {
    uint16_t dist_left_mm;
    uint16_t dist_center_mm;
    uint16_t dist_right_mm;
    bool     online[3];
} ToFArrayState_t;

extern ToFArrayState_t g_ToF;

void VL53L1X_TriBus_Init(void);
void VL53L1X_TriBus_Update50Hz(void);

#endif
