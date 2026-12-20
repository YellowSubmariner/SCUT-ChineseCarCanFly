#include "I2C_DualBus.h"
#include "Delay.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t scl_pin;
    uint16_t sda_pin;
    uint16_t half_us;
} SoftI2C_t;

static const SoftI2C_t s_bus[2] = {
    { GW_I2C_PORT,     GW_I2C_SCL_PIN,     GW_I2C_SDA_PIN,     3U }, /* ~160kHz safe for 10k 5V pullup */
    { BUS3V3_I2C_PORT, BUS3V3_I2C_SCL_PIN, BUS3V3_I2C_SDA_PIN, 2U }  /* ~250kHz fast for ToF + OLED */
};

static void scl_h(uint8_t b) { GPIO_SetBits(s_bus[b].port, s_bus[b].scl_pin); }
static void scl_l(uint8_t b) { GPIO_ResetBits(s_bus[b].port, s_bus[b].scl_pin); }
static void sda_h(uint8_t b) { GPIO_SetBits(s_bus[b].port, s_bus[b].sda_pin); }
static void sda_l(uint8_t b) { GPIO_ResetBits(s_bus[b].port, s_bus[b].sda_pin); }
static uint8_t sda_in(uint8_t b) { return GPIO_ReadInputDataBit(s_bus[b].port, s_bus[b].sda_pin); }

void I2C_DualBus_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    gpio.GPIO_Pin = GW_I2C_SCL_PIN | GW_I2C_SDA_PIN;
    GPIO_Init(GW_I2C_PORT, &gpio);
    scl_h(0U); sda_h(0U);

    gpio.GPIO_Pin = BUS3V3_I2C_SCL_PIN | BUS3V3_I2C_SDA_PIN;
    GPIO_Init(BUS3V3_I2C_PORT, &gpio);
    scl_h(1U); sda_h(1U);

    I2C_Bus_Recover(0U);
    I2C_Bus_Recover(1U);
}

void I2C_Bus_Recover(uint8_t b)
{
    uint8_t i;
    uint16_t d = s_bus[b].half_us;
    sda_h(b);
    for (i = 0U; i < 9U; i++)
    {
        scl_l(b); Delay_us(d);
        scl_h(b); Delay_us(d);
        if (sda_in(b) == Bit_SET) break;
    }
    sda_l(b); Delay_us(d);
    scl_h(b); Delay_us(d);
    sda_h(b); Delay_us(d);
}

static void i2c_start(uint8_t b)
{
    uint16_t d = s_bus[b].half_us;
    sda_h(b); scl_h(b); Delay_us(d);
    sda_l(b); Delay_us(d);
    scl_l(b);
}

static void i2c_stop(uint8_t b)
{
    uint16_t d = s_bus[b].half_us;
    scl_l(b); sda_l(b); Delay_us(d);
    scl_h(b); Delay_us(d);
    sda_h(b); Delay_us(d);
}

static bool i2c_tx_byte(uint8_t b, uint8_t byte)
{
    uint8_t i;
    bool ack;
    uint16_t d = s_bus[b].half_us;
    for (i = 0U; i < 8U; i++)
    {
        if (byte & 0x80U) sda_h(b); else sda_l(b);
        byte <<= 1U;
        Delay_us(2U); /* t_LOW >= 1.3us Fast-Mode spec compliance */
        scl_h(b); Delay_us(d);
        scl_l(b);
    }
    sda_h(b); Delay_us(2U);
    scl_h(b); Delay_us(d);
    ack = (sda_in(b) == Bit_RESET);
    scl_l(b); Delay_us(1U);
    return ack;
}

static uint8_t i2c_rx_byte(uint8_t b, bool ack)
{
    uint8_t i, val = 0U;
    uint16_t d = s_bus[b].half_us;
    sda_h(b);
    for (i = 0U; i < 8U; i++)
    {
        val <<= 1U;
        Delay_us(2U); /* t_LOW >= 1.3us */
        scl_h(b); Delay_us(d);
        if (sda_in(b) == Bit_SET) val |= 0x01U;
        scl_l(b);
    }
    if (ack) sda_l(b); else sda_h(b);
    Delay_us(2U);
    scl_h(b); Delay_us(d);
    scl_l(b); Delay_us(1U);
    sda_h(b);
    return val;
}

bool I2C_WriteBytes(uint8_t bus, uint8_t addr7, const uint8_t *buf, uint16_t len)
{
    uint16_t i;
    i2c_start(bus);
    if (!i2c_tx_byte(bus, (uint8_t)(addr7 << 1U))) { i2c_stop(bus); return false; }
    for (i = 0U; i < len; i++)
    {
        if (!i2c_tx_byte(bus, buf[i])) { i2c_stop(bus); return false; }
    }
    i2c_stop(bus);
    return true;
}

bool I2C_ReadBytes(uint8_t bus, uint8_t addr7, uint8_t *buf, uint16_t len)
{
    uint16_t i;
    i2c_start(bus);
    if (!i2c_tx_byte(bus, (uint8_t)((addr7 << 1U) | 0x01U))) { i2c_stop(bus); return false; }
    for (i = 0U; i < len; i++)
    {
        buf[i] = i2c_rx_byte(bus, (i + 1U) < len);
    }
    i2c_stop(bus);
    return true;
}

bool I2C_WriteThenRead(uint8_t bus, uint8_t addr7, const uint8_t *tx, uint16_t tx_len,
                       uint8_t *rx, uint16_t rx_len)
{
    uint16_t i;
    i2c_start(bus);
    if (!i2c_tx_byte(bus, (uint8_t)(addr7 << 1U))) { i2c_stop(bus); return false; }
    for (i = 0U; i < tx_len; i++)
    {
        if (!i2c_tx_byte(bus, tx[i])) { i2c_stop(bus); return false; }
    }
    i2c_start(bus);
    if (!i2c_tx_byte(bus, (uint8_t)((addr7 << 1U) | 0x01U))) { i2c_stop(bus); return false; }
    for (i = 0U; i < rx_len; i++)
    {
        rx[i] = i2c_rx_byte(bus, (i + 1U) < rx_len);
    }
    i2c_stop(bus);
    return true;
}

bool I2C_Probe(uint8_t bus, uint8_t addr7)
{
    bool ok;
    i2c_start(bus);
    ok = i2c_tx_byte(bus, (uint8_t)(addr7 << 1U));
    i2c_stop(bus);
    return ok;
}
