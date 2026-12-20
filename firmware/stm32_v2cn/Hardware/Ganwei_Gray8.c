#include "Ganwei_Gray8.h"
#include "I2C_DualBus.h"
#include "Delay.h"

GanweiState_t g_Gray = {
    .online = false,
    .i2c_addr7 = 0x4CU,
    .pos_error_mm = 0.0f,
    .d_pos_mms = 0.0f,
    .line_detected = false,
    .cross_bar = false
};

void Ganwei_Gray8_Init(void)
{
    uint8_t addr;
    uint8_t ping_cmd = GW_CMD_PING;
    uint8_t ping_resp = 0U;
    uint8_t i;

    /* Default sensible calibration bounds (Ganwei V3 outputs ~20..60 on black, ~180..240 on white) */
    for (i = 0U; i < 8U; i++)
    {
        g_Gray.cal_black[i] = 45U;
        g_Gray.cal_white[i] = 210U;
    }

    /* Auto-scan 0x4C..0x4F with 200ms retry loop (Ganwei MCU may boot slower than STM32!) */
    g_Gray.online = false;
    uint8_t retry;
    for (retry = 0U; retry < 20U && !g_Gray.online; retry++)
    {
        for (addr = 0x4CU; addr <= 0x4FU; addr++)
        {
            if (I2C_WriteThenRead(I2C_BUS_GANWEI_5V, addr, &ping_cmd, 1U, &ping_resp, 1U) &&
                ping_resp == GW_PING_ACK_VAL)
            {
                g_Gray.i2c_addr7 = addr;
                g_Gray.online = true;
                break;
            }
        }
        if (!g_Gray.online) Delay_ms(10U);
    }

    if (g_Gray.online)
    {
        /* Pre-select continuous 8-channel analog read command (0xB0) */
        uint8_t cmd = GW_CMD_ANALOG_8CH;
        I2C_WriteBytes(I2C_BUS_GANWEI_5V, g_Gray.i2c_addr7, &cmd, 1U);
    }
}

void Ganwei_Gray8_CalibReset(void)
{
    uint8_t i;
    for (i = 0U; i < 8U; i++)
    {
        g_Gray.cal_black[i] = 255U;
        g_Gray.cal_white[i] = 0U;
    }
}

static bool read_8ch_analog(void)
{
    uint8_t cmd = GW_CMD_ANALOG_8CH;
    if (!g_Gray.online) return false;
    if (!I2C_WriteThenRead(I2C_BUS_GANWEI_5V, g_Gray.i2c_addr7, &cmd, 1U, g_Gray.raw_analog, 8U))
    {
        I2C_Bus_Recover(I2C_BUS_GANWEI_5V);
        return false;
    }
    return true;
}

void Ganwei_Gray8_CalibStep(void)
{
    uint8_t i;
    if (!read_8ch_analog()) return;
    for (i = 0U; i < 8U; i++)
    {
        if (g_Gray.raw_analog[i] < g_Gray.cal_black[i]) g_Gray.cal_black[i] = g_Gray.raw_analog[i];
        if (g_Gray.raw_analog[i] > g_Gray.cal_white[i]) g_Gray.cal_white[i] = g_Gray.raw_analog[i];
    }
}

void Ganwei_Gray8_Update250Hz(void)
{
    uint8_t i;
    float w_sum = 0.0f;
    float w_tot = 0.0f;
    uint8_t black_cnt = 0U;
    uint8_t peak_idx = 0U;
    uint16_t peak_val = 0U;

    if (!read_8ch_analog())
    {
        /* Clear latched crossbar flag on I2C read failure to avoid stale finish-line debounce ticks */
        g_Gray.cross_bar = 0U;
        return;
    }

    /* Ch0 = +42mm (Left) ... Ch7 = -42mm (Right) with 12.0mm pitch */
    for (i = 0U; i < 8U; i++)
    {
        int32_t span = (int32_t)g_Gray.cal_white[i] - (int32_t)g_Gray.cal_black[i];
        int32_t dark = 0;
        if (span > 25)
        {
            /* Lower analog reading = darker black line */
            dark = ((int32_t)g_Gray.cal_white[i] - (int32_t)g_Gray.raw_analog[i]) * 1000 / span;
        }
        if (dark < 0) dark = 0;
        if (dark > 1000) dark = 1000;
        g_Gray.norm_dark[i] = (uint16_t)dark;

        if (dark > 550) black_cnt++;
        if ((uint16_t)dark > peak_val)
        {
            peak_val = (uint16_t)dark;
            peak_idx = i;
        }

        if (dark > 90)
        {
            float y_mm = 42.0f - (float)i * GRAY_PITCH_MM;
            w_sum += (float)dark * y_mm;
            w_tot += (float)dark;
        }
    }

    /* >=5 of 8 channels dark (48mm span) catches 20mm finish crossbar cleanly even at >=10 deg yaw! */
    g_Gray.cross_bar = (black_cnt >= 5U);

    float prev = g_Gray.pos_error_mm;
    if (peak_val >= 240U && w_tot > 180.0f)
    {
        float centroid = w_sum / w_tot;
        /* 3-point parabolic sub-pixel refinement */
        if (peak_idx > 0U && peak_idx < 7U)
        {
            float yl = (float)g_Gray.norm_dark[peak_idx - 1U];
            float yc = (float)g_Gray.norm_dark[peak_idx];
            float yr = (float)g_Gray.norm_dark[peak_idx + 1U];
            float den = yl - 2.0f * yc + yr;
            if (den < -10.0f)
            {
                float delta = 0.5f * (yl - yr) / den;
                float para = 42.0f - ((float)peak_idx + delta) * GRAY_PITCH_MM;
                centroid = 0.65f * centroid + 0.35f * para;
            }
        }
        g_Gray.pos_error_mm = centroid;
        g_Gray.line_detected = true;
    }
    else
    {
        g_Gray.line_detected = false;
        g_Gray.pos_error_mm = (prev >= 0.0f) ? 45.0f : -45.0f;
    }

    float raw_d = (g_Gray.pos_error_mm - prev) * 250.0f;
    g_Gray.d_pos_mms += 0.30f * (raw_d - g_Gray.d_pos_mms);
}
