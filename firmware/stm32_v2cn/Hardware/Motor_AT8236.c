#include "Motor_AT8236.h"

void Motor_AT8236_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef oc;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* PB6..PB9 -> TIM4 CH1..CH4 20.0 kHz Ultrasonic Silent PWM for Dual AT8236 */
    gpio.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    tb.TIM_Period = MOTOR_PWM_ARR;       /* 3599 -> 72 MHz / 3600 = 20.0 kHz */
    tb.TIM_Prescaler = 0U;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM4, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse = 0U;
    oc.TIM_OCPolarity = TIM_OCPolarity_High;

    TIM_OC1Init(TIM4, &oc);
    TIM_OC2Init(TIM4, &oc);
    TIM_OC3Init(TIM4, &oc);
    TIM_OC4Init(TIM4, &oc);

    TIM_OC1PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM4, ENABLE);
    TIM_Cmd(TIM4, ENABLE);
}

/*
 * AT8236 Slow-Decay Drive/Brake PWM (highest velocity linearity & zero deadzone):
 *   Forward (u > 0): IN1 = FULL, IN2 = FULL - u
 *   Reverse (u < 0): IN1 = FULL - |u|, IN2 = FULL
 *   Active Brake:    IN1 = FULL, IN2 = FULL
 *   Coast Stop:      IN1 = 0,    IN2 = 0
 */
static void apply_ch(uint8_t is_right, int16_t pwm)
{
    uint16_t full = MOTOR_PWM_ARR + 1U;
    uint16_t c1, c2;

    if (pwm > (int16_t)MOTOR_PWM_MAX) pwm = (int16_t)MOTOR_PWM_MAX;
    if (pwm < -(int16_t)MOTOR_PWM_MAX) pwm = -(int16_t)MOTOR_PWM_MAX;

    if (pwm >= 0)
    {
        c1 = full;
        c2 = (uint16_t)(full - (uint16_t)pwm);
    }
    else
    {
        uint16_t mag = (uint16_t)(-pwm);
        c1 = (uint16_t)(full - mag);
        c2 = full;
    }

    if (!is_right)
    {
        TIM_SetCompare1(TIM4, c1);
        TIM_SetCompare2(TIM4, c2);
    }
    else
    {
        TIM_SetCompare3(TIM4, c1);
        TIM_SetCompare4(TIM4, c2);
    }
}

void Motor_SetPWM(int16_t left_pwm, int16_t right_pwm)
{
    apply_ch(0U, left_pwm);
    apply_ch(1U, right_pwm);
}

void Motor_ActiveBrake(void)
{
    uint16_t full = MOTOR_PWM_ARR + 1U;
    TIM_SetCompare1(TIM4, full);
    TIM_SetCompare2(TIM4, full);
    TIM_SetCompare3(TIM4, full);
    TIM_SetCompare4(TIM4, full);
}

void Motor_CoastStop(void)
{
    TIM_SetCompare1(TIM4, 0U);
    TIM_SetCompare2(TIM4, 0U);
    TIM_SetCompare3(TIM4, 0U);
    TIM_SetCompare4(TIM4, 0U);
}
