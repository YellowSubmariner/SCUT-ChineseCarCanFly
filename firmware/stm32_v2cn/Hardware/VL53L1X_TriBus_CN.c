#include "VL53L1X_TriBus_CN.h"
#include "I2C_DualBus.h"
#include "Delay.h"

ToFArrayState_t g_ToF = {4000U, 4000U, 4000U, {false, false, false}};

/* ST Official VL53L1X ULD 91-byte default configuration (Registers 0x002D .. 0x0087) */
static const uint8_t s_vl53l1x_default_cfg[91] = {
    0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00,
    0x00, 0xff, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0b, 0x00, 0x00, 0x02, 0x0a, 0x21,
    0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00,
    0x00, 0x01, 0xcc, 0x0f, 0x01, 0xf1, 0x0d, 0x01, 0x68, 0x00, 0x80, 0x08, 0xb8, 0x00, 0x00, 0x00,
    0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e, 0x0e, 0x00,
    0x00, 0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00
};

static bool vl53_wr8(uint8_t addr7, uint16_t reg16, uint8_t val)
{
    uint8_t buf[3] = { (uint8_t)(reg16 >> 8U), (uint8_t)(reg16 & 0xFFU), val };
    return I2C_WriteBytes(I2C_BUS_SENSOR_3V3, addr7, buf, 3U);
}

static bool vl53_rd8(uint8_t addr7, uint16_t reg16, uint8_t *out)
{
    uint8_t reg[2] = { (uint8_t)(reg16 >> 8U), (uint8_t)(reg16 & 0xFFU) };
    return I2C_WriteThenRead(I2C_BUS_SENSOR_3V3, addr7, reg, 2U, out, 1U);
}

static bool vl53_rd16(uint8_t addr7, uint16_t reg16, uint16_t *out)
{
    uint8_t reg[2] = { (uint8_t)(reg16 >> 8U), (uint8_t)(reg16 & 0xFFU) };
    uint8_t rx[2];
    if (!I2C_WriteThenRead(I2C_BUS_SENSOR_3V3, addr7, reg, 2U, rx, 2U)) return false;
    *out = (uint16_t)(((uint16_t)rx[0] << 8U) | rx[1]);
    return true;
}

static bool vl53_boot_single(uint16_t xshut_pin, uint8_t new_addr7)
{
    uint16_t model_id = 0U;
    uint8_t boot_stat = 0U;
    uint16_t i;

    /* Release open-drain XSHUT so module's own 2.8V pull-up wakes sensor safely! */
    GPIO_SetBits(TOF_XSHUT_PORT, xshut_pin);

    /* Poll FIRMWARE__SYSTEM_STATUS (0x00E5) until bit0 == 1 (up to 30 ms) */
    for (i = 0U; i < 30U; i++)
    {
        Delay_ms(1U);
        if (vl53_rd8(VL53L1X_ADDR_DEFAULT, 0x00E5U, &boot_stat) && ((boot_stat & 0x01U) != 0U))
        {
            break;
        }
    }

    if (!vl53_rd16(VL53L1X_ADDR_DEFAULT, 0x010FU, &model_id) || (model_id != 0xEACCU))
    {
        GPIO_ResetBits(TOF_XSHUT_PORT, xshut_pin); /* Hold failed sensor in reset so next sensor won't collide at 0x29 */
        return false;
    }

    /* Assign unique 7-bit I2C slave address (0x0001) */
    if (!vl53_wr8(VL53L1X_ADDR_DEFAULT, 0x0001U, (uint8_t)(new_addr7 & 0x7FU)))
    {
        GPIO_ResetBits(TOF_XSHUT_PORT, xshut_pin);
        return false;
    }

    /* Load ST ULD 91-byte default configuration */
    for (i = 0U; i < 91U; i++)
    {
        vl53_wr8(new_addr7, (uint16_t)(0x002DU + i), s_vl53l1x_default_cfg[i]);
    }

    /* CRITICAL ST ULD VL53L1X_SensorInit() 6-STEP VHV TEMPERATURE CALIBRATION! */
    vl53_wr8(new_addr7, 0x0087U, 0x40U); /* Start dummy range */
    for (i = 0U; i < 120U; i++)
    {
        Delay_ms(1U);
        if (vl53_rd8(new_addr7, 0x0031U, &boot_stat) && ((boot_stat & 0x01U) == 0U)) break;
    }
    vl53_wr8(new_addr7, 0x0086U, 0x01U); /* Clear interrupt */
    vl53_wr8(new_addr7, 0x0087U, 0x00U); /* Stop ranging */
    vl53_wr8(new_addr7, 0x0008U, 0x09U); /* VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND */
    vl53_wr8(new_addr7, 0x000BU, 0x00U); /* Start VHV from previous temp */

    /* Set 16x8 horizontal wide-flat SPAD ROI via ST ULD exact registers:
     * 0x007F = ROI_CONFIG__USER_ROI_CENTRE_SPAD -> 199 (0xC7, optical center)
     * 0x0080 = ROI_CONFIG__USER_ROI_REQUESTED_GLOBAL_XY_SIZE -> 0x7F (16x8) */
    vl53_wr8(new_addr7, 0x007FU, 199U);
    vl53_wr8(new_addr7, 0x0080U, 0x7FU);

    /* Start continuous ranging (SYSTEM__MODE_START = 0x40) */
    vl53_wr8(new_addr7, 0x0086U, 0x01U);
    vl53_wr8(new_addr7, 0x0087U, 0x40U);
    return true;
}

void VL53L1X_TriBus_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* CRITICAL: Use Open-Drain on XSHUT so STM32 NEVER drives 3.3V into VL53L1X 2.8V XSHUT! */
    gpio.GPIO_Pin = TOF_XSHUT_LEFT_PIN | TOF_XSHUT_CENTER_PIN | TOF_XSHUT_RIGHT_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_Init(TOF_XSHUT_PORT, &gpio);

    /* Hold all 3 sensors in hardware reset */
    GPIO_ResetBits(TOF_XSHUT_PORT, TOF_XSHUT_LEFT_PIN | TOF_XSHUT_CENTER_PIN | TOF_XSHUT_RIGHT_PIN);
    Delay_ms(10U);

    g_ToF.online[0] = vl53_boot_single(TOF_XSHUT_LEFT_PIN, VL53L1X_ADDR_LEFT);
    g_ToF.online[1] = vl53_boot_single(TOF_XSHUT_CENTER_PIN, VL53L1X_ADDR_CENTER);
    g_ToF.online[2] = vl53_boot_single(TOF_XSHUT_RIGHT_PIN, VL53L1X_ADDR_RIGHT);
}

static uint16_t vl53_poll_if_ready(uint8_t addr7, uint16_t prev_mm)
{
    uint8_t hv_stat = 0U;
    uint8_t range_stat = 0U;
    uint16_t raw_mm = prev_mm;

    /* Check GPIO__TIO_HV_STATUS (0x0031): bit0 == 0 indicates new range ready (default active low) */
    if (!vl53_rd8(addr7, 0x0031U, &hv_stat))
    {
        I2C_Bus_Recover(I2C_BUS_SENSOR_3V3);
        return prev_mm;
    }
    if ((hv_stat & 0x01U) != 0U)
    {
        return prev_mm; /* Measurement still integrating */
    }

    if (vl53_rd8(addr7, 0x0089U, &range_stat) && vl53_rd16(addr7, 0x0096U, &raw_mm))
    {
        vl53_wr8(addr7, 0x0086U, 0x01U); /* Clear interrupt for next frame */
        /* Valid ST range status codes: 9 (Valid) or 6 (Sigma warn, acceptable at long range) */
        uint8_t code = (uint8_t)(range_stat & 0x1FU);
        if ((code == 9U || code == 6U) && raw_mm >= 30U && raw_mm <= 4000U)
        {
            return raw_mm;
        }
        return 4000U; /* Out of range -> open corridor */
    }
    return prev_mm;
}

void VL53L1X_TriBus_Update50Hz(void)
{
    if (g_ToF.online[0])
    {
        uint16_t d = vl53_poll_if_ready(VL53L1X_ADDR_LEFT, g_ToF.dist_left_mm);
        g_ToF.dist_left_mm = (uint16_t)((3U * g_ToF.dist_left_mm + d) >> 2U);
    }
    if (g_ToF.online[1])
    {
        uint16_t d = vl53_poll_if_ready(VL53L1X_ADDR_CENTER, g_ToF.dist_center_mm);
        g_ToF.dist_center_mm = (uint16_t)((2U * g_ToF.dist_center_mm + 2U * d) >> 2U);
    }
    if (g_ToF.online[2])
    {
        uint16_t d = vl53_poll_if_ready(VL53L1X_ADDR_RIGHT, g_ToF.dist_right_mm);
        g_ToF.dist_right_mm = (uint16_t)((3U * g_ToF.dist_right_mm + d) >> 2U);
    }
}
