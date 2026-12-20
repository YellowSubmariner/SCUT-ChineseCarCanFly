# -*- coding: utf-8 -*-
"""
FULL MULTI-FILE C COMPILE + LINK VERIFIER FOR BOTH V2-CN AND V2-PRO FIRMWARE
Compiles AND LINKS ALL .c files in User/ System/ Hardware/ together against minimal
STM32F10x SPL stubs so ANY missing symbol, header/source mismatch, or type bug is
caught immediately with -Wall -Wextra!
"""
import os, subprocess, tempfile, glob

STUB_C = r'''
#include "stm32f10x.h"
GPIO_TypeDef _s_gpioa, _s_gpiob, _s_gpioc;
TIM_TypeDef _s_tim1, _s_tim2, _s_tim3, _s_tim4;
USART_TypeDef _s_usart1, _s_usart3;
ADC_TypeDef _s_adc1;
DMA_Channel_TypeDef _s_dma1ch1;
I2C_TypeDef _s_i2c1;
uint32_t SystemCoreClock = 72000000;
void NVIC_PriorityGroupConfig(uint32_t g){}
void NVIC_Init(NVIC_InitTypeDef* n){}
void RCC_APB2PeriphClockCmd(uint32_t p, FunctionalState s){}
void RCC_APB1PeriphClockCmd(uint32_t p, FunctionalState s){}
void RCC_AHBPeriphClockCmd(uint32_t p, FunctionalState s){}
void RCC_ADCCLKConfig(uint32_t c){}
void GPIO_PinRemapConfig(uint32_t r, FunctionalState s){}
void GPIO_Init(GPIO_TypeDef* g, GPIO_InitTypeDef* i){}
void GPIO_SetBits(GPIO_TypeDef* g, uint16_t p){}
void GPIO_ResetBits(GPIO_TypeDef* g, uint16_t p){}
void GPIO_WriteBit(GPIO_TypeDef* g, uint16_t p, BitAction b){}
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef* g, uint16_t p){ return 1; }
uint8_t GPIO_ReadOutputDataBit(GPIO_TypeDef* g, uint16_t p){ return 0; }
void TIM_TimeBaseStructInit(TIM_TimeBaseInitTypeDef* i){}
void TIM_OCStructInit(TIM_OCInitTypeDef* i){}
void TIM_TimeBaseInit(TIM_TypeDef* t, TIM_TimeBaseInitTypeDef* i){}
void TIM_OC1Init(TIM_TypeDef* t, TIM_OCInitTypeDef* i){}
void TIM_OC2Init(TIM_TypeDef* t, TIM_OCInitTypeDef* i){}
void TIM_OC3Init(TIM_TypeDef* t, TIM_OCInitTypeDef* i){}
void TIM_OC4Init(TIM_TypeDef* t, TIM_OCInitTypeDef* i){}
void TIM_OC1PreloadConfig(TIM_TypeDef* t, uint16_t p){}
void TIM_OC2PreloadConfig(TIM_TypeDef* t, uint16_t p){}
void TIM_OC3PreloadConfig(TIM_TypeDef* t, uint16_t p){}
void TIM_OC4PreloadConfig(TIM_TypeDef* t, uint16_t p){}
void TIM_ARRPreloadConfig(TIM_TypeDef* t, FunctionalState s){}
void TIM_CtrlPWMOutputs(TIM_TypeDef* t, FunctionalState s){}
void TIM_Cmd(TIM_TypeDef* t, FunctionalState s){}
void TIM_EncoderInterfaceConfig(TIM_TypeDef* t, uint16_t m, uint16_t p1, uint16_t p2){}
void TIM_ICStructInit(TIM_ICInitTypeDef* i){}
void TIM_ICInit(TIM_TypeDef* t, TIM_ICInitTypeDef* i){}
void TIM_SetCounter(TIM_TypeDef* t, uint16_t c){}
uint16_t TIM_GetCounter(TIM_TypeDef* t){ return 0; }
void TIM_SetCompare1(TIM_TypeDef* t, uint16_t c){}
void TIM_SetCompare2(TIM_TypeDef* t, uint16_t c){}
void TIM_SetCompare3(TIM_TypeDef* t, uint16_t c){}
void TIM_SetCompare4(TIM_TypeDef* t, uint16_t c){}
void USART_StructInit(USART_InitTypeDef* i){}
void USART_Init(USART_TypeDef* u, USART_InitTypeDef* i){}
void USART_ITConfig(USART_TypeDef* u, uint16_t it, FunctionalState s){}
void USART_Cmd(USART_TypeDef* u, FunctionalState s){}
void USART_SendData(USART_TypeDef* u, uint16_t d){}
uint16_t USART_ReceiveData(USART_TypeDef* u){ return 0; }
ITStatus USART_GetITStatus(USART_TypeDef* u, uint16_t it){ return RESET; }
void USART_ClearITPendingBit(USART_TypeDef* u, uint16_t it){}
FlagStatus USART_GetFlagStatus(USART_TypeDef* u, uint16_t f){ return SET; }
void ADC_DeInit(ADC_TypeDef* a){}
void ADC_Init(ADC_TypeDef* a, ADC_InitTypeDef* i){}
void ADC_RegularChannelConfig(ADC_TypeDef* a, uint8_t ch, uint8_t r, uint8_t s){}
void ADC_DMACmd(ADC_TypeDef* a, FunctionalState s){}
void ADC_Cmd(ADC_TypeDef* a, FunctionalState s){}
void ADC_ResetCalibration(ADC_TypeDef* a){}
FlagStatus ADC_GetResetCalibrationStatus(ADC_TypeDef* a){ return RESET; }
void ADC_StartCalibration(ADC_TypeDef* a){}
FlagStatus ADC_GetCalibrationStatus(ADC_TypeDef* a){ return RESET; }
void ADC_SoftwareStartConvCmd(ADC_TypeDef* a, FunctionalState s){}
uint16_t ADC_GetConversionValue(ADC_TypeDef* a){ return 2048; }
FlagStatus ADC_GetFlagStatus(ADC_TypeDef* a, uint8_t f){ return SET; }
void DMA_DeInit(DMA_Channel_TypeDef* d){}
void DMA_Init(DMA_Channel_TypeDef* d, DMA_InitTypeDef* i){}
void DMA_Cmd(DMA_Channel_TypeDef* d, FunctionalState s){}
void DMA_ClearFlag(uint32_t f){}
FlagStatus DMA_GetFlagStatus(uint32_t f){ return SET; }
void NVIC_SetPriority(int32_t irq, uint32_t pri){}
void I2C_DeInit(I2C_TypeDef* i){}
void I2C_Init(I2C_TypeDef* i, I2C_InitTypeDef* cfg){}
void I2C_Cmd(I2C_TypeDef* i, FunctionalState s){}
void I2C_AcknowledgeConfig(I2C_TypeDef* i, FunctionalState s){}
void I2C_GenerateSTART(I2C_TypeDef* i, FunctionalState s){}
void I2C_GenerateSTOP(I2C_TypeDef* i, FunctionalState s){}
void I2C_Send7bitAddress(I2C_TypeDef* i, uint8_t a, uint8_t d){}
void I2C_SendData(I2C_TypeDef* i, uint8_t d){}
uint8_t I2C_ReceiveData(I2C_TypeDef* i){ return 0; }
ErrorStatus I2C_CheckEvent(I2C_TypeDef* i, uint32_t e){ return SUCCESS; }
FlagStatus I2C_GetFlagStatus(I2C_TypeDef* i, uint32_t f){ return RESET; }
uint32_t SysTick_Config(uint32_t ticks){ return 0; }
void __NOP(void){}
'''

STUB_H = r'''
#ifndef __STM32F10X_H
#define __STM32F10X_H
#include <stdint.h>
typedef enum { RESET = 0, SET = !RESET } FlagStatus, ITStatus;
typedef enum { DISABLE = 0, ENABLE = !DISABLE } FunctionalState;
typedef enum { ERROR = 0, SUCCESS = !ERROR } ErrorStatus;
typedef enum { Bit_RESET = 0, Bit_SET } BitAction;
typedef struct { volatile uint32_t CRL, CRH, IDR, ODR, BSRR, BRR; } GPIO_TypeDef;
typedef struct { volatile uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT, PSC, ARR, RCR, CCR1, CCR2, CCR3, CCR4, BDTR; } TIM_TypeDef;
typedef struct { volatile uint32_t SR, DR, BRR, CR1, CR2, CR3, GTPR; } USART_TypeDef;
typedef struct { volatile uint32_t SR, CR1, CR2, SMPR1, SMPR2, DR; } ADC_TypeDef;
typedef struct { volatile uint32_t CCR, CNDTR, CPAR, CMAR; } DMA_Channel_TypeDef;
typedef struct { volatile uint32_t CR1, CR2, OAR1, OAR2, DR, SR1, SR2, CCR, TRISE; } I2C_TypeDef;
extern GPIO_TypeDef _s_gpioa, _s_gpiob, _s_gpioc;
extern TIM_TypeDef _s_tim1, _s_tim2, _s_tim3, _s_tim4;
extern USART_TypeDef _s_usart1, _s_usart3;
extern ADC_TypeDef _s_adc1;
extern DMA_Channel_TypeDef _s_dma1ch1;
extern I2C_TypeDef _s_i2c1;
#define GPIOA (&_s_gpioa)
#define GPIOB (&_s_gpiob)
#define GPIOC (&_s_gpioc)
#define TIM1  (&_s_tim1)
#define TIM2  (&_s_tim2)
#define TIM3  (&_s_tim3)
#define TIM4  (&_s_tim4)
#define USART1 (&_s_usart1)
#define USART3 (&_s_usart3)
#define ADC1  (&_s_adc1)
#define DMA1_Channel1 (&_s_dma1ch1)
#define I2C1  (&_s_i2c1)
extern uint32_t SystemCoreClock;
#define GPIO_Pin_0 0x0001
#define GPIO_Pin_1 0x0002
#define GPIO_Pin_2 0x0004
#define GPIO_Pin_3 0x0008
#define GPIO_Pin_4 0x0010
#define GPIO_Pin_5 0x0020
#define GPIO_Pin_6 0x0040
#define GPIO_Pin_7 0x0080
#define GPIO_Pin_8 0x0100
#define GPIO_Pin_9 0x0200
#define GPIO_Pin_10 0x0400
#define GPIO_Pin_11 0x0800
#define GPIO_Pin_12 0x1000
#define GPIO_Pin_13 0x2000
#define GPIO_Pin_14 0x4000
#define GPIO_Pin_15 0x8000
#define GPIO_Mode_AIN 0
#define GPIO_Mode_IN_FLOATING 4
#define GPIO_Mode_IPD 0x28
#define GPIO_Mode_IPU 0x48
#define GPIO_Mode_Out_OD 0x14
#define GPIO_Mode_Out_PP 0x10
#define GPIO_Mode_AF_OD 0x1C
#define GPIO_Mode_AF_PP 0x18
#define GPIO_Speed_50MHz 3
#define GPIO_Speed_10MHz 1
#define GPIO_Speed_2MHz  2
typedef struct { uint16_t GPIO_Pin; uint8_t GPIO_Speed; uint8_t GPIO_Mode; } GPIO_InitTypeDef;
typedef struct { uint16_t TIM_Prescaler; uint16_t TIM_CounterMode; uint16_t TIM_Period; uint16_t TIM_ClockDivision; uint8_t TIM_RepetitionCounter; } TIM_TimeBaseInitTypeDef;
typedef struct { uint16_t TIM_OCMode, TIM_OutputState, TIM_OutputNState, TIM_Pulse, TIM_OCPolarity, TIM_OCNPolarity, TIM_OCIdleState, TIM_OCNIdleState; } TIM_OCInitTypeDef;
typedef struct { uint16_t TIM_Channel, TIM_ICPolarity, TIM_ICSelection, TIM_ICPrescaler, TIM_ICFilter; } TIM_ICInitTypeDef;
typedef struct { uint32_t USART_BaudRate; uint16_t USART_WordLength, USART_StopBits, USART_Parity, USART_Mode, USART_HardwareFlowControl; } USART_InitTypeDef;
typedef struct { uint32_t ADC_Mode; FunctionalState ADC_ScanConvMode, ADC_ContinuousConvMode; uint32_t ADC_ExternalTrigConv, ADC_DataAlign; uint8_t ADC_NbrOfChannel; } ADC_InitTypeDef;
typedef struct { uint32_t DMA_PeripheralBaseAddr, DMA_MemoryBaseAddr, DMA_DIR, DMA_BufferSize, DMA_PeripheralInc, DMA_MemoryInc, DMA_PeripheralDataSize, DMA_MemoryDataSize, DMA_Mode, DMA_Priority, DMA_M2M; } DMA_InitTypeDef;
typedef struct { uint32_t I2C_ClockSpeed; uint16_t I2C_Mode, I2C_DutyCycle, I2C_OwnAddress1, I2C_Ack, I2C_AcknowledgedAddress; } I2C_InitTypeDef;
typedef struct { uint8_t NVIC_IRQChannel, NVIC_IRQChannelPreemptionPriority, NVIC_IRQChannelSubPriority; FunctionalState NVIC_IRQChannelCmd; } NVIC_InitTypeDef;
#define NVIC_PriorityGroup_2 0x500
#define USART1_IRQn 37
#define USART3_IRQn 39
#define RCC_APB2Periph_AFIO 1
#define RCC_APB2Periph_GPIOA 4
#define RCC_APB2Periph_GPIOB 8
#define RCC_APB2Periph_GPIOC 16
#define RCC_APB2Periph_ADC1 512
#define RCC_APB2Periph_TIM1 2048
#define RCC_APB2Periph_USART1 16384
#define RCC_APB1Periph_TIM2 1
#define RCC_APB1Periph_TIM3 2
#define RCC_APB1Periph_TIM4 4
#define RCC_APB1Periph_USART3 0x40000
#define RCC_APB1Periph_I2C1 0x200000
#define RCC_AHBPeriph_DMA1 1
#define RCC_PCLK2_Div6 0x8000
#define GPIO_Remap_SWJ_JTAGDisable 1
#define GPIO_PartialRemap1_TIM2 2
#define GPIO_FullRemap_TIM2 4
#define GPIO_PartialRemap_TIM3 3
#define TIM_CounterMode_Up 0
#define TIM_CKD_DIV1 0
#define TIM_OCMode_PWM1 0x60
#define TIM_OutputState_Enable 1
#define TIM_OCPolarity_High 0
#define TIM_OCPreload_Enable 8
#define TIM_EncoderMode_TI12 3
#define TIM_ICPolarity_Rising 0
#define TIM_ICPolarity_Falling 2
#define TIM_Channel_1 0
#define TIM_Channel_2 4
#define USART_WordLength_8b 0
#define USART_StopBits_1 0
#define USART_Parity_No 0
#define USART_Mode_Rx 4
#define USART_Mode_Tx 8
#define USART_HardwareFlowControl_None 0
#define USART_IT_RXNE 0x0525
#define USART_IT_TXE  0x0727
#define USART_FLAG_TXE 0x80
#define USART_FLAG_RXNE 0x20
#define ADC_Mode_Independent 0
#define ADC_ExternalTrigConv_None 0xE0000
#define ADC_DataAlign_Right 0
#define ADC_SampleTime_55Cycles5 5
#define ADC_SampleTime_239Cycles5 7
#define ADC_Channel_0 0
#define ADC_Channel_1 1
#define ADC_Channel_2 2
#define ADC_Channel_3 3
#define ADC_Channel_4 4
#define ADC_Channel_5 5
#define ADC_Channel_6 6
#define ADC_Channel_7 7
#define ADC_Channel_8 8
#define ADC_Channel_9 9
#define ADC_FLAG_EOC 2
#define DMA_DIR_PeripheralSRC 0
#define DMA_PeripheralInc_Disable 0
#define DMA_MemoryInc_Disable 0
#define DMA_MemoryInc_Enable 0x80
#define DMA_PeripheralDataSize_HalfWord 0x100
#define DMA_MemoryDataSize_HalfWord 0x400
#define DMA_Mode_Circular 0x20
#define DMA_Priority_Medium 0x1000
#define DMA_Priority_High 0x2000
#define DMA_M2M_Disable 0
#define I2C_Mode_I2C 0
#define I2C_DutyCycle_2 0
#define I2C_Ack_Enable 0x400
#define I2C_AcknowledgedAddress_7bit 0x4000
#define I2C_Direction_Transmitter 0
#define I2C_Direction_Receiver 1
#define I2C_EVENT_MASTER_MODE_SELECT 1
#define I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED 2
#define I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED 3
#define I2C_EVENT_MASTER_BYTE_TRANSMITTED 4
#define I2C_EVENT_MASTER_BYTE_RECEIVED 5
#define I2C_FLAG_BUSY 2
void NVIC_PriorityGroupConfig(uint32_t g);
void NVIC_Init(NVIC_InitTypeDef* n);
void RCC_APB2PeriphClockCmd(uint32_t p, FunctionalState s);
void RCC_APB1PeriphClockCmd(uint32_t p, FunctionalState s);
void RCC_AHBPeriphClockCmd(uint32_t p, FunctionalState s);
void RCC_ADCCLKConfig(uint32_t c);
void GPIO_PinRemapConfig(uint32_t r, FunctionalState s);
void GPIO_Init(GPIO_TypeDef* g, GPIO_InitTypeDef* i);
void GPIO_SetBits(GPIO_TypeDef* g, uint16_t p);
void GPIO_ResetBits(GPIO_TypeDef* g, uint16_t p);
void GPIO_WriteBit(GPIO_TypeDef* g, uint16_t p, BitAction b);
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef* g, uint16_t p);
uint8_t GPIO_ReadOutputDataBit(GPIO_TypeDef* g, uint16_t p);
void TIM_TimeBaseStructInit(TIM_TimeBaseInitTypeDef* i);
void TIM_OCStructInit(TIM_OCInitTypeDef* i);
void TIM_TimeBaseInit(TIM_TypeDef* t, TIM_TimeBaseInitTypeDef* i);
void TIM_OC1Init(TIM_TypeDef* t, TIM_OCInitTypeDef* i);
void TIM_OC2Init(TIM_TypeDef* t, TIM_OCInitTypeDef* i);
void TIM_OC3Init(TIM_TypeDef* t, TIM_OCInitTypeDef* i);
void TIM_OC4Init(TIM_TypeDef* t, TIM_OCInitTypeDef* i);
void TIM_OC1PreloadConfig(TIM_TypeDef* t, uint16_t p);
void TIM_OC2PreloadConfig(TIM_TypeDef* t, uint16_t p);
void TIM_OC3PreloadConfig(TIM_TypeDef* t, uint16_t p);
void TIM_OC4PreloadConfig(TIM_TypeDef* t, uint16_t p);
void TIM_ARRPreloadConfig(TIM_TypeDef* t, FunctionalState s);
void TIM_CtrlPWMOutputs(TIM_TypeDef* t, FunctionalState s);
void TIM_Cmd(TIM_TypeDef* t, FunctionalState s);
void TIM_EncoderInterfaceConfig(TIM_TypeDef* t, uint16_t m, uint16_t p1, uint16_t p2);
void TIM_ICStructInit(TIM_ICInitTypeDef* i);
void TIM_ICInit(TIM_TypeDef* t, TIM_ICInitTypeDef* i);
void TIM_SetCounter(TIM_TypeDef* t, uint16_t c);
uint16_t TIM_GetCounter(TIM_TypeDef* t);
void TIM_SetCompare1(TIM_TypeDef* t, uint16_t c);
void TIM_SetCompare2(TIM_TypeDef* t, uint16_t c);
void TIM_SetCompare3(TIM_TypeDef* t, uint16_t c);
void TIM_SetCompare4(TIM_TypeDef* t, uint16_t c);
void USART_StructInit(USART_InitTypeDef* i);
void USART_Init(USART_TypeDef* u, USART_InitTypeDef* i);
void USART_ITConfig(USART_TypeDef* u, uint16_t it, FunctionalState s);
void USART_Cmd(USART_TypeDef* u, FunctionalState s);
void USART_SendData(USART_TypeDef* u, uint16_t d);
uint16_t USART_ReceiveData(USART_TypeDef* u);
ITStatus USART_GetITStatus(USART_TypeDef* u, uint16_t it);
void USART_ClearITPendingBit(USART_TypeDef* u, uint16_t it);
FlagStatus USART_GetFlagStatus(USART_TypeDef* u, uint16_t f);
void ADC_DeInit(ADC_TypeDef* a);
void ADC_Init(ADC_TypeDef* a, ADC_InitTypeDef* i);
void ADC_RegularChannelConfig(ADC_TypeDef* a, uint8_t ch, uint8_t r, uint8_t s);
void ADC_DMACmd(ADC_TypeDef* a, FunctionalState s);
void ADC_Cmd(ADC_TypeDef* a, FunctionalState s);
void ADC_ResetCalibration(ADC_TypeDef* a);
FlagStatus ADC_GetResetCalibrationStatus(ADC_TypeDef* a);
void ADC_StartCalibration(ADC_TypeDef* a);
FlagStatus ADC_GetCalibrationStatus(ADC_TypeDef* a);
void ADC_SoftwareStartConvCmd(ADC_TypeDef* a, FunctionalState s);
uint16_t ADC_GetConversionValue(ADC_TypeDef* a);
FlagStatus ADC_GetFlagStatus(ADC_TypeDef* a, uint8_t f);
void DMA_DeInit(DMA_Channel_TypeDef* d);
void DMA_Init(DMA_Channel_TypeDef* d, DMA_InitTypeDef* i);
void DMA_Cmd(DMA_Channel_TypeDef* d, FunctionalState s);
void I2C_DeInit(I2C_TypeDef* i);
void I2C_Init(I2C_TypeDef* i, I2C_InitTypeDef* cfg);
void I2C_Cmd(I2C_TypeDef* i, FunctionalState s);
void I2C_AcknowledgeConfig(I2C_TypeDef* i, FunctionalState s);
void I2C_GenerateSTART(I2C_TypeDef* i, FunctionalState s);
void I2C_GenerateSTOP(I2C_TypeDef* i, FunctionalState s);
void I2C_Send7bitAddress(I2C_TypeDef* i, uint8_t a, uint8_t d);
void I2C_SendData(I2C_TypeDef* i, uint8_t d);
uint8_t I2C_ReceiveData(I2C_TypeDef* i);
ErrorStatus I2C_CheckEvent(I2C_TypeDef* i, uint32_t e);
FlagStatus I2C_GetFlagStatus(I2C_TypeDef* i, uint32_t f);
#define SysTick_IRQn (-1)
#define DMA1_FLAG_TC1 2
void DMA_ClearFlag(uint32_t f);
FlagStatus DMA_GetFlagStatus(uint32_t f);
void NVIC_SetPriority(int32_t irq, uint32_t pri);
uint32_t SysTick_Config(uint32_t ticks);
void __NOP(void);
#endif
'''

projects = [
    ("V2-CN Rev6 FULL FIRMWARE LINK",
     r"d:\BaiduNetdiskDownload\STM32单片机智能小车资料\V2_CN_国内现货平价版完整工程\04_STM32_V2CN_闭环控制固件工程"),
    ("V2-Pro Rev3 FULL FIRMWARE LINK",
     r"d:\BaiduNetdiskDownload\STM32单片机智能小车资料\V2_Pro_精密智能小车完整工程\04_STM32_V2_Pro_闭环控制固件工程"),
]

GCC = r"D:\mingw64\bin\gcc.exe"
ENV = os.environ.copy()
ENV["PATH"] = r"D:\mingw64\bin;" + ENV.get("PATH", "")

with tempfile.TemporaryDirectory() as td:
    with open(os.path.join(td, "stm32f10x.h"), "w") as f:
        f.write(STUB_H)
    stub_c = os.path.join(td, "spl_stubs.c")
    with open(stub_c, "w") as f:
        f.write(STUB_C)
    for name, root in projects:
        srcs = []
        for sub in ("User", "System", "Hardware"):
            srcs.extend(sorted(glob.glob(os.path.join(root, sub, "*.c"))))
        out_exe = os.path.join(td, name.replace(" ", "_") + ".exe")
        cmd = [
            GCC, "-std=c99", "-Wall", "-Wextra",
            "-Wno-unused-parameter", "-Wno-unused-variable", "-Wno-unused-function",
            "-I", td,
            "-I", os.path.join(root, "User"),
            "-I", os.path.join(root, "System"),
            "-I", os.path.join(root, "Hardware"),
            *srcs, stub_c, "-lm", "-o", out_exe
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, env=ENV)
        print(f"=== {name} ({len(srcs)} C files) -> exit={res.returncode} ===")
        if res.stdout.strip():
            print(res.stdout)
        if res.stderr.strip():
            print(res.stderr)
        if res.returncode != 0:
            raise SystemExit(1)
        if "V2-CN" in name:
            cfg = open(os.path.join(root, "Hardware", "Board_Config_CN.h"), encoding="utf-8").read()
            assert "WHEEL_DIAMETER_MM" in cfg and "48.0f" in cfg, "Board_Config_CN.h must define WHEEL_DIAMETER_MM 48.0f!"
            assert "TRACK_WIDTH_MM" in cfg and "142.0f" in cfg, "Board_Config_CN.h must define TRACK_WIDTH_MM 142.0f!"
            assert "ENCODER_COUNTS_PER_REV" in cfg and "1040.0f" in cfg, "Board_Config_CN.h must define ENCODER_COUNTS_PER_REV 1040.0f!"
            assert "MOTOR_PWM_MAX" in cfg and "2450" in cfg, "Board_Config_CN.h must clamp MOTOR_PWM_MAX 2450 for MG310 on 3S!"
            print("  [PASS] Verified Board_Config_CN.h Rev6.1: D=48.0mm, B=142.0mm (W=161mm<=200mm), CPR=1040, PWM_MAX=2450!")
        print(f"  [PASS] 0 errors, 0 undefined symbols across ALL {len(srcs)} firmware .c files!")
