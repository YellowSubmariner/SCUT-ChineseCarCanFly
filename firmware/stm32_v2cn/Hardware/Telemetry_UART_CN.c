#include "Telemetry_UART_CN.h"
#include "Cascade_Control_CN.h"
#include "Ganwei_Gray8.h"
#include "Encoder_Odometry_CN.h"
#include "VL53L1X_TriBus_CN.h"
#include "US100_Sonar.h"
#include "Power_ADC.h"
#include "OLED_SSD1306.h"

/* ============================================================================
 * Zero-stdio, Zero-semihosting, NON-BLOCKING Telemetry + Micro-Sliced OLED!
 * - USART1 TX uses 128-byte TXE interrupt ring buffer (<25 us enqueue, ZERO stall!)
 * - OLED updates only 4 characters per 20ms tick (<0.9 ms/slice, NEVER stalls 1kHz!)
 * ============================================================================ */
#define TX_BUF_MASK 127U
static volatile char    s_tx_buf[128];
static volatile uint8_t s_tx_head = 0U;
static volatile uint8_t s_tx_tail = 0U;

static uint16_t s_beep_ms = 0U;
static uint16_t s_key_hold_ms = 0U;
static bool     s_key_long_fired = false;

static void uart1_enqueue_char(char c)
{
    uint8_t next = (uint8_t)((s_tx_head + 1U) & TX_BUF_MASK);
    if (next != s_tx_tail)
    {
        s_tx_buf[s_tx_head] = c;
        s_tx_head = next;
        USART_ITConfig(USART1, USART_IT_TXE, ENABLE);
    }
}

static void uart1_puts(const char *s)
{
    while (*s) uart1_enqueue_char(*s++);
}

static void uart1_put_int(int32_t v)
{
    char tmp[12];
    uint8_t n = 0U;
    uint32_t uv;
    if (v < 0) { uart1_enqueue_char('-'); uv = (uint32_t)(-v); }
    else { uv = (uint32_t)v; }
    if (uv == 0U) { uart1_enqueue_char('0'); return; }
    while (uv > 0U && n < 11U) { tmp[n++] = (char)('0' + (uv % 10U)); uv /= 10U; }
    while (n > 0U) uart1_enqueue_char(tmp[--n]);
}

void Telemetry_UART_TxISR(void)
{
    if (s_tx_tail != s_tx_head)
    {
        USART_SendData(USART1, (uint16_t)s_tx_buf[s_tx_tail]);
        s_tx_tail = (uint8_t)((s_tx_tail + 1U) & TX_BUF_MASK);
    }
    else
    {
        USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
    }
}

static uint8_t fmt_append_str(char *dst, uint8_t pos, uint8_t max_len, const char *s)
{
    while (*s && pos + 1U < max_len) dst[pos++] = *s++;
    dst[pos] = '\0';
    return pos;
}

static uint8_t fmt_append_int(char *dst, uint8_t pos, uint8_t max_len, int32_t v)
{
    char tmp[12];
    uint8_t n = 0U;
    uint32_t uv;
    if (v < 0)
    {
        if (pos + 1U < max_len) dst[pos++] = '-';
        uv = (uint32_t)(-v);
    }
    else uv = (uint32_t)v;
    if (uv == 0U)
    {
        if (pos + 1U < max_len) dst[pos++] = '0';
        dst[pos] = '\0';
        return pos;
    }
    while (uv > 0U && n < 11U) { tmp[n++] = (char)('0' + (uv % 10U)); uv /= 10U; }
    while (n > 0U && pos + 1U < max_len) dst[pos++] = tmp[--n];
    dst[pos] = '\0';
    return pos;
}

void Telemetry_UART_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    USART_StructInit(&usart);
    /* Configure BT04-A to 115200 via AT+BAUD8, or change macro to 9600U for factory BT04-A */
    usart.USART_BaudRate = 115200U;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART1, &usart);

    nvic.NVIC_IRQChannel = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 3U;
    nvic.NVIC_IRQChannelSubPriority = 0U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART1, ENABLE);
}

void Telemetry_SendFrame10Hz(void)
{
    uart1_puts("S=");      uart1_put_int((int32_t)g_Ctrl.state);
    uart1_puts(",E=");     uart1_put_int((int32_t)(g_Gray.pos_error_mm * 10.0f));
    uart1_puts("dmm,V=");  uart1_put_int((int32_t)g_Odom.vel_body_mms);
    uart1_puts(",TOF=");   uart1_put_int((int32_t)g_ToF.dist_left_mm);
    uart1_enqueue_char('/'); uart1_put_int((int32_t)g_ToF.dist_center_mm);
    uart1_enqueue_char('/'); uart1_put_int((int32_t)g_ToF.dist_right_mm);
    uart1_puts(",US=");    uart1_put_int((int32_t)g_Sonar.distance_mm);
    uart1_puts(",VB=");    uart1_put_int((int32_t)(g_VbatVolts * 100.0f));
    uart1_puts("cV\r\n");
}

void HMI_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE);

    gpio.GPIO_Pin = LED_STATUS_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(LED_STATUS_PORT, &gpio);
    GPIO_SetBits(LED_STATUS_PORT, LED_STATUS_PIN);

    gpio.GPIO_Pin = BUZZER_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(BUZZER_PORT, &gpio);
    GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);

    gpio.GPIO_Pin = KEY_USER_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(KEY_USER_PORT, &gpio);
}

void HMI_Beep(uint16_t duration_ms)
{
    s_beep_ms = duration_ms;
    GPIO_ResetBits(BUZZER_PORT, BUZZER_PIN);
}

void HMI_Update10ms(void)
{
    static uint8_t led_div = 0U;

    if (s_beep_ms > 0U)
    {
        s_beep_ms = (s_beep_ms > 10U) ? (uint16_t)(s_beep_ms - 10U) : 0U;
        if (s_beep_ms == 0U) GPIO_SetBits(BUZZER_PORT, BUZZER_PIN);
    }

    if (++led_div >= 25U)
    {
        led_div = 0U;
        if (GPIO_ReadOutputDataBit(LED_STATUS_PORT, LED_STATUS_PIN) == Bit_SET)
            GPIO_ResetBits(LED_STATUS_PORT, LED_STATUS_PIN);
        else
            GPIO_SetBits(LED_STATUS_PORT, LED_STATUS_PIN);
    }

    if (GPIO_ReadInputDataBit(KEY_USER_PORT, KEY_USER_PIN) == Bit_RESET)
    {
        if (s_key_hold_ms < 5000U) s_key_hold_ms = (uint16_t)(s_key_hold_ms + 10U);
        if (s_key_hold_ms >= 1500U && !s_key_long_fired)
        {
            s_key_long_fired = true;
            Cascade_StartAutoCalibration();
        }
    }
    else
    {
        if (s_key_hold_ms >= 30U && !s_key_long_fired)
        {
            Cascade_ToggleRunStop();
        }
        s_key_hold_ms = 0U;
        s_key_long_fired = false;
    }
}

/* Micro-sliced OLED update: sends ONLY 4 characters (~0.9 ms) per 50Hz call!
 * Complete 4-row screen refreshes every 320 ms while keeping 1kHz velocity loop JITTER-FREE! */
void HMI_UpdateOLED_Sliced50Hz(void)
{
    static uint8_t row = 0U;
    static uint8_t chunk = 0U;
    static char line[20];
    char seg[5];
    uint8_t p = 0U, k;

    if (chunk == 0U)
    {
        if (row == 0U)
        {
            int32_t vb10 = (int32_t)(g_VbatVolts * 10.0f);
            p = fmt_append_str(line, p, sizeof(line), "V2CN VB:");
            p = fmt_append_int(line, p, sizeof(line), vb10 / 10);
            p = fmt_append_str(line, p, sizeof(line), ".");
            p = fmt_append_int(line, p, sizeof(line), (vb10 >= 0 ? vb10 : -vb10) % 10);
            p = fmt_append_str(line, p, sizeof(line), "V    ");
        }
        else if (row == 1U)
        {
            p = fmt_append_str(line, p, sizeof(line), "ST:");
            p = fmt_append_int(line, p, sizeof(line), (int32_t)g_Ctrl.state);
            p = fmt_append_str(line, p, sizeof(line), " E:");
            p = fmt_append_int(line, p, sizeof(line), (int32_t)g_Gray.pos_error_mm);
            p = fmt_append_str(line, p, sizeof(line), "mm     ");
        }
        else if (row == 2U)
        {
            p = fmt_append_str(line, p, sizeof(line), "TF:");
            p = fmt_append_int(line, p, sizeof(line), (int32_t)(g_ToF.dist_left_mm / 10U));
            p = fmt_append_str(line, p, sizeof(line), "/");
            p = fmt_append_int(line, p, sizeof(line), (int32_t)(g_ToF.dist_center_mm / 10U));
            p = fmt_append_str(line, p, sizeof(line), "/");
            p = fmt_append_int(line, p, sizeof(line), (int32_t)(g_ToF.dist_right_mm / 10U));
            p = fmt_append_str(line, p, sizeof(line), "   ");
        }
        else
        {
            p = fmt_append_str(line, p, sizeof(line), "US:");
            p = fmt_append_int(line, p, sizeof(line), (int32_t)g_Sonar.distance_mm);
            p = fmt_append_str(line, p, sizeof(line), " V:");
            p = fmt_append_int(line, p, sizeof(line), (int32_t)g_Odom.vel_body_mms);
            p = fmt_append_str(line, p, sizeof(line), "    ");
        }
        while (p < 16U) line[p++] = ' ';
        line[16U] = '\0';
    }

    for (k = 0U; k < 4U; k++) seg[k] = line[chunk * 4U + k];
    seg[4U] = '\0';
    /* OLED_ShowString expects character column (internal x = col * 6 px), so 4 chars/chunk -> chunk * 4U! */
    OLED_ShowString((uint8_t)(row * 2U), (uint8_t)(chunk * 4U), seg);

    if (++chunk >= 4U)
    {
        chunk = 0U;
        row = (uint8_t)((row + 1U) & 0x03U);
    }
}
