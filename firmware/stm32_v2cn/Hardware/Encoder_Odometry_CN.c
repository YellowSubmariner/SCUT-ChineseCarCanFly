#include "Encoder_Odometry_CN.h"
#include <math.h>

OdometryState_t g_Odom = {0};

static uint16_t s_prev_l = 0U;
static uint16_t s_prev_r = 0U;

static void config_encoder_timer(TIM_TypeDef *tim, uint8_t invert)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_ICInitTypeDef ic;

    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Period = 0xFFFFU;
    tb.TIM_Prescaler = 0U;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(tim, &tb);

    /* Configure BOTH CH1 and CH2 digital glitch filters (ICFilter=6) BEFORE encoder mode! */
    TIM_ICStructInit(&ic);
    ic.TIM_ICFilter = 0x06U;
    ic.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(tim, &ic);
    ic.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(tim, &ic);

    /* Now configure quadrature encoder interface cleanly without losing CH2 filter */
    TIM_EncoderInterfaceConfig(
        tim,
        TIM_EncoderMode_TI12,
        TIM_ICPolarity_Rising,
        invert ? TIM_ICPolarity_Falling : TIM_ICPolarity_Rising
    );

    TIM_SetCounter(tim, 0U);
    TIM_Cmd(tim, ENABLE);
}

void Encoder_Odometry_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3, ENABLE);

    /* Disable JTAG to free PA15/PB3/PB4 while keeping PA13/PA14 SWD 100% active */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    GPIO_PinRemapConfig(GPIO_PartialRemap1_TIM2, ENABLE); /* PA15, PB3 */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);  /* PB4, PB5 */

    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin = GPIO_Pin_15;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5;
    GPIO_Init(GPIOB, &gpio);

    config_encoder_timer(TIM2, LEFT_ENC_INVERT);
    config_encoder_timer(TIM3, RIGHT_ENC_INVERT);
    s_prev_l = 0U;
    s_prev_r = 0U;
}

void Encoder_Odometry_Update1kHz(void)
{
    uint16_t now_l = TIM_GetCounter(TIM2);
    uint16_t now_r = TIM_GetCounter(TIM3);

    int16_t dl = (int16_t)(now_l - s_prev_l);
    int16_t dr = (int16_t)(now_r - s_prev_r);
    s_prev_l = now_l;
    s_prev_r = now_r;

    g_Odom.total_ticks_left += (int32_t)dl;
    g_Odom.total_ticks_right += (int32_t)dr;

    float ds_l = (float)dl * MM_PER_ENCODER_COUNT;
    float ds_r = (float)dr * MM_PER_ENCODER_COUNT;

    g_Odom.vel_left_mms  += 0.22f * (ds_l * 1000.0f - g_Odom.vel_left_mms);
    g_Odom.vel_right_mms += 0.22f * (ds_r * 1000.0f - g_Odom.vel_right_mms);
    g_Odom.vel_body_mms   = 0.5f * (g_Odom.vel_left_mms + g_Odom.vel_right_mms);
    g_Odom.omega_rads     = (g_Odom.vel_right_mms - g_Odom.vel_left_mms) / TRACK_WIDTH_MM;

    float ds_c = 0.5f * (ds_l + ds_r);
    float d_yaw = (ds_r - ds_l) / TRACK_WIDTH_MM;
    float mid_yaw = g_Odom.yaw_rad + 0.5f * d_yaw;

    g_Odom.x_mm += ds_c * cosf(mid_yaw);
    g_Odom.y_mm += ds_c * sinf(mid_yaw);
    g_Odom.yaw_rad += d_yaw;

    if (g_Odom.yaw_rad > 3.14159265f) g_Odom.yaw_rad -= 6.28318531f;
    if (g_Odom.yaw_rad < -3.14159265f) g_Odom.yaw_rad += 6.28318531f;
}

void Encoder_Odometry_ResetPose(void)
{
    g_Odom.x_mm = 0.0f;
    g_Odom.y_mm = 0.0f;
    g_Odom.yaw_rad = 0.0f;
    g_Odom.total_ticks_left = 0;
    g_Odom.total_ticks_right = 0;
    g_Odom.vel_left_mms = 0.0f;
    g_Odom.vel_right_mms = 0.0f;
    g_Odom.vel_body_mms = 0.0f;
    g_Odom.omega_rads = 0.0f;
}
