#include "Servo_ES08MD.h"

void Servo_ES08MD_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_TIM1, ENABLE);

    /* PA8 -> TIM1_CH1 50Hz Precision 1.0us Digital Servo Output */
    gpio.GPIO_Pin = GPIO_Pin_8;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    tb.TIM_Period = 20000U - 1U;     /* 20,000 us = 20.0 ms (50 Hz) */
    tb.TIM_Prescaler = 72U - 1U;     /* 72 MHz / 72 = 1.0 MHz (1 tick = 1.0 us!) */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM1, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse = 1500U;            /* Neutral 1500 us = 0.0 deg straight ahead */
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC1Init(TIM1, &oc);

    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE); /* Required for Advanced Timer TIM1 MOE! */
    TIM_Cmd(TIM1, ENABLE);
}

void Servo_ES08MD_SetPanDeg(float deg_yaw)
{
    if (deg_yaw > 85.0f) deg_yaw = 85.0f;
    if (deg_yaw < -85.0f) deg_yaw = -85.0f;

    /* EMAX ES08MD II spec: 1500 us neutral, 700..2300 us for +-80 deg (~10.0 us/deg) */
    uint16_t pulse_us = (uint16_t)(1500.0f + deg_yaw * 10.0f);
    TIM_SetCompare1(TIM1, pulse_us);
}
