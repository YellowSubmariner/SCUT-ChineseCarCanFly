/* Thin STM32 Register Bridge to run REAL V2-Pro Rev2 C firmware in 1000Hz SIL with MuJoCo 4.0.1! */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "stm32f10x.h"
#include "Board_Config.h"
#include "Motor_DRV8874.h"
#include "Encoder_Odometry.h"
#include "QTRX_LineArray.h"
#include "VL53L1X_TriBus.h"
#include "US100_Sonar.h"
#include "Servo_ES08MD.h"
#include "Telemetry_UART.h"
#include "Cascade_Control.h"
#include "SysTick_Task.h"

/* Simulated Hardware Peripherals */
static TIM_TypeDef s_tim1, s_tim2, s_tim3, s_tim4;
static ADC_TypeDef s_adc1;
static USART_TypeDef s_usart1, s_usart3;
static DMA_Channel_TypeDef s_dma1;
static CoreDebug_Type s_cd;
static DWT_Type s_dwt;
TIM_TypeDef *TIM1 = &s_tim1, *TIM2 = &s_tim2, *TIM3 = &s_tim3, *TIM4 = &s_tim4;
ADC_TypeDef *ADC1 = &s_adc1;
USART_TypeDef *USART1 = &s_usart1, *USART3 = &s_usart3;
DMA_Channel_TypeDef *DMA1_Channel1 = &s_dma1;
CoreDebug_Type *CoreDebug = &s_cd;
DWT_Type *DWT = &s_dwt;
uint32_t SystemCoreClock = 72000000U;

/* Stub globals for drivers not stepped via I2C */
LineSensorState_t g_Line = { .pos_error_mm = 0.0f, .d_pos_mms = 0.0f, .line_detected = true, .vbat_volts = 11.1f, .motor_current_amps = 0.2f };
ToFArrayState_t g_ToF = { 4000U, 4000U, 4000U, {true, true, true} };
US100State_t g_Sonar = { 4500U, 25, false };
static uint32_t s_sim_ms = 0U;
static float s_servo_deg = 0.0f;

/* Minimal StdPeriph register implementations */
void RCC_APB2PeriphClockCmd(uint32_t a, FunctionalState b) { (void)a; (void)b; }
void RCC_APB1PeriphClockCmd(uint32_t a, FunctionalState b) { (void)a; (void)b; }
void RCC_AHBPeriphClockCmd(uint32_t a, FunctionalState b) { (void)a; (void)b; }
void RCC_ADCCLKConfig(uint32_t a) { (void)a; }
void GPIO_Init(GPIO_TypeDef* p, GPIO_InitTypeDef* i) { (void)p; (void)i; }
void GPIO_PinRemapConfig(uint32_t a, FunctionalState b) { (void)a; (void)b; }
void GPIO_SetBits(GPIO_TypeDef* p, uint16_t b) { (void)p; (void)b; }
void GPIO_ResetBits(GPIO_TypeDef* p, uint16_t b) { (void)p; (void)b; }
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef* p, uint16_t b) { (void)p; (void)b; return 1U; }
uint8_t GPIO_ReadOutputDataBit(GPIO_TypeDef* p, uint16_t b) { (void)p; (void)b; return 1U; }
void NVIC_PriorityGroupConfig(uint32_t a) { (void)a; }
void NVIC_Init(NVIC_InitTypeDef* i) { (void)i; }
uint32_t SysTick_Config(uint32_t a) { (void)a; return 0U; }
void TIM_TimeBaseStructInit(TIM_TimeBaseInitTypeDef* t) { memset(t, 0, sizeof(*t)); }
void TIM_TimeBaseInit(TIM_TypeDef* t, TIM_TimeBaseInitTypeDef* i) { t->ARR = i->TIM_Period; }
void TIM_OCStructInit(TIM_OCInitTypeDef* o) { memset(o, 0, sizeof(*o)); }
void TIM_OC1Init(TIM_TypeDef* t, TIM_OCInitTypeDef* o) { (void)t; (void)o; }
void TIM_OC2Init(TIM_TypeDef* t, TIM_OCInitTypeDef* o) { (void)t; (void)o; }
void TIM_OC3Init(TIM_TypeDef* t, TIM_OCInitTypeDef* o) { (void)t; (void)o; }
void TIM_OC4Init(TIM_TypeDef* t, TIM_OCInitTypeDef* o) { (void)t; (void)o; }
void TIM_OC1PreloadConfig(TIM_TypeDef* t, uint16_t a) { (void)t; (void)a; }
void TIM_OC2PreloadConfig(TIM_TypeDef* t, uint16_t a) { (void)t; (void)a; }
void TIM_OC3PreloadConfig(TIM_TypeDef* t, uint16_t a) { (void)t; (void)a; }
void TIM_OC4PreloadConfig(TIM_TypeDef* t, uint16_t a) { (void)t; (void)a; }
void TIM_ARRPreloadConfig(TIM_TypeDef* t, FunctionalState a) { (void)t; (void)a; }
void TIM_CtrlPWMOutputs(TIM_TypeDef* t, FunctionalState a) { (void)t; (void)a; }
void TIM_Cmd(TIM_TypeDef* t, FunctionalState a) { (void)t; (void)a; }
void TIM_SetCompare1(TIM_TypeDef* t, uint16_t v) { t->CCR1 = v; }
void TIM_SetCompare2(TIM_TypeDef* t, uint16_t v) { t->CCR2 = v; }
void TIM_SetCompare3(TIM_TypeDef* t, uint16_t v) { t->CCR3 = v; }
void TIM_SetCompare4(TIM_TypeDef* t, uint16_t v) { t->CCR4 = v; }
void TIM_ICStructInit(TIM_ICInitTypeDef* i) { memset(i, 0, sizeof(*i)); }
void TIM_ICInit(TIM_TypeDef* t, TIM_ICInitTypeDef* i) { (void)t; (void)i; }
void TIM_EncoderInterfaceConfig(TIM_TypeDef* t, uint16_t a, uint16_t b, uint16_t c) { (void)t; (void)a; (void)b; (void)c; }
void TIM_SetCounter(TIM_TypeDef* t, uint16_t v) { t->CNT = v; }
uint16_t TIM_GetCounter(TIM_TypeDef* t) { return (uint16_t)(t->CNT & 0xFFFFU); }

uint32_t Millis(void) { return s_sim_ms; }
void Servo_ES08MD_SetPanDeg(float deg) { s_servo_deg = deg; }
void HMI_Beep(uint16_t ms) { (void)ms; }
void QTRX_CalibrateReset(void) {}
void QTRX_CalibrateStep(void) {}
void QTRX_Update250Hz(void) {}
void QTRX_UpdateAnalogPower1kHz(void) {}
void VL53L1X_TriBus_Update50Hz(void) {}
void US100_Sonar_Trigger50Hz(void) {}

int main(void)
{
    Motor_DRV8874_Init();
    Encoder_Odometry_Init();
    Cascade_Control_Init();

    char buf[256];
    while (fgets(buf, sizeof(buf), stdin) != NULL)
    {
        if (buf[0] == 'Q') break;
        if (buf[0] == 'R')
        {
            /* Reset & Start Line Track */
            s_sim_ms = 0U;
            TIM2->CNT = 0U; TIM3->CNT = 0U;
            TIM4->CCR1 = 0U; TIM4->CCR2 = 0U; TIM4->CCR3 = 0U; TIM4->CCR4 = 0U;
            Encoder_Odometry_ResetPose();
            Cascade_Control_Init();
            int allow_bypass = 1;
            sscanf(buf + 1, "%d", &allow_bypass);
            g_Ctrl.allow_auto_bypass = (allow_bypass != 0);
            Cascade_ToggleRunStop(); /* Enters NAV_LINE_TRACK */
            printf("OK\n");
            fflush(stdout);
            continue;
        }
        /* Step packet: S <ms> <enc_l> <enc_r> <line_err_mm> <d_err_mms> <line_det> <tof_l> <tof_c> <tof_r> <sonar_mm> <sonar_ok> <vbat> <ibus> */
        unsigned int ms, enc_l, enc_r, line_det, tof_l, tof_c, tof_r, sonar_mm, sonar_ok;
        float line_err, d_err, vbat, ibus;
        if (sscanf(buf, "S %u %u %u %f %f %u %u %u %u %u %u %f %f",
                   &ms, &enc_l, &enc_r, &line_err, &d_err, &line_det,
                   &tof_l, &tof_c, &tof_r, &sonar_mm, &sonar_ok, &vbat, &ibus) == 13)
        {
            s_sim_ms = ms;
            TIM2->CNT = (uint16_t)(enc_l & 0xFFFFU);
            TIM3->CNT = (uint16_t)(enc_r & 0xFFFFU);
            g_Line.pos_error_mm = line_err;
            g_Line.d_pos_mms = d_err;
            g_Line.line_detected = (line_det != 0U);
            g_Line.vbat_volts = vbat;
            g_Line.motor_current_amps = ibus;
            g_ToF.dist_left_mm = (uint16_t)tof_l;
            g_ToF.dist_center_mm = (uint16_t)tof_c;
            g_ToF.dist_right_mm = (uint16_t)tof_r;
            g_Sonar.distance_mm = (uint16_t)sonar_mm;
            g_Sonar.valid = (sonar_ok != 0U);

            /* Execute REAL STM32 multi-rate tasks exactly as in main.c! */
            Cascade_UpdateInnerVelocity1kHz();
            if ((ms % 4U) == 0U)  Cascade_UpdateOuterLine250Hz();
            if ((ms % 20U) == 0U) Cascade_UpdateObstacle50Hz();

            /* Decode signed slow-decay PWM duty from real TIM4 CCR1..CCR4 registers! */
            int pwm_l = (TIM4->CCR1 == 0U && TIM4->CCR2 == 0U) ? 0 : (int)TIM4->CCR1 - (int)TIM4->CCR2;
            int pwm_r = (TIM4->CCR3 == 0U && TIM4->CCR4 == 0U) ? 0 : (int)TIM4->CCR3 - (int)TIM4->CCR4;
            int brake_l = (TIM4->CCR1 == MOTOR_PWM_MAX && TIM4->CCR2 == MOTOR_PWM_MAX) ? 1 : 0;
            int brake_r = (TIM4->CCR3 == MOTOR_PWM_MAX && TIM4->CCR4 == MOTOR_PWM_MAX) ? 1 : 0;
            printf("%d %d %d %d %d %.2f %.2f %.2f\n",
                   pwm_l, pwm_r, brake_l, brake_r, (int)g_Ctrl.state,
                   g_Odom.vel_left_mms, g_Odom.vel_right_mms, s_servo_deg);
            fflush(stdout);
        }
    }
    return 0;
}
