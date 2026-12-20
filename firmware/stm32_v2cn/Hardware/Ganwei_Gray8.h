#ifndef __GANWEI_GRAY8_H
#define __GANWEI_GRAY8_H

#include "Board_Config_CN.h"

/* Ganwei V3 8-Channel Grayscale Sensor I2C Command Set (Official Manual Rev 2025) */
#define GW_CMD_PING             0xAAU   /* Returns 0x66 if alive */
#define GW_PING_ACK_VAL         0x66U
#define GW_CMD_DIGITAL_MODE     0xDDU   /* 1 byte bitmask: bit0=Ch1 .. bit7=Ch8 */
#define GW_CMD_ANALOG_8CH       0xB0U   /* 8 bytes compressed 8-bit filtered analog values */

typedef struct {
    bool     online;
    uint8_t  i2c_addr7;             /* Auto-detected in [0x4C .. 0x4F] */
    uint8_t  raw_analog[8];         /* Filtered 0..255 analog values (High = White, Low = Black) */
    uint8_t  digital_mask;          /* Hardware hysteresis comparator bitmask */
    uint16_t cal_black[8];          /* Dark line reference */
    uint16_t cal_white[8];          /* White background reference */
    uint16_t norm_dark[8];          /* 0..1000 normalized blackness */
    float    pos_error_mm;          /* Sub-mm line center (+Y Left, -Y Right) */
    float    d_pos_mms;             /* Filtered lateral derivative (mm/s) */
    bool     line_detected;
    bool     cross_bar;
} GanweiState_t;

extern GanweiState_t g_Gray;

void Ganwei_Gray8_Init(void);
void Ganwei_Gray8_CalibReset(void);
void Ganwei_Gray8_CalibStep(void);
void Ganwei_Gray8_Update250Hz(void);

#endif
