#ifndef __BOARD_CONFIG_CN_H
#define __BOARD_CONFIG_CN_H

#include "stm32f10x.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * V2-CN (China Domestic Budget & Competition Edition) EXACT CONSTANTS
 * Verified against Blue Pill Schematic (No PC14/15 crystal conflict, No PA11/12 USB conflict)
 * ============================================================================ */

/* Mechanical & Powertrain Geometry (Matches Rev6.1 Competition-Compliant DXF & 3D CAD 1:1)
 * Overall Envelope: 216.0(L) x 161.0(W) x 93.9(H) mm -> Strictly <= 250 x 200 x 200 mm (+39mm width margin!) */
#define WHEEL_DIAMETER_MM           48.0f       /* Wheeltec Ø48x19mm high-grip rubber wheel (3mm direct press-fit, NO coupler!) */
#define WHEEL_CIRCUMFERENCE_MM      150.7964f   /* PI * 48.0 mm */
#define TRACK_WIDTH_MM              142.0f      /* Center-to-center wheel track B (Rev6.1: |Y|=71.0mm, 3.55mm gap clears M3 heads -> W=161.0mm <= 200mm!) */
#define LOOKAHEAD_DIST_MM           82.0f       /* Axle to Ganwei V3 sensor centerline Ls (Ls/B=0.577, ultra-agile S-curve tracking!) */

/* Wheeltec MG310 Hall Encoder Motor (1:20 ratio, 13 PPR -> 13 * 4 * 20 = 1040.0 counts/rev;
 * NOTE: Some 20.409:1 batches measure 1061.3 counts/rev — verify 1 wheel revolution during bench test!) */
#define ENCODER_COUNTS_PER_REV      1040.0f
#define MM_PER_ENCODER_COUNT        (WHEEL_CIRCUMFERENCE_MM / ENCODER_COUNTS_PER_REV)

/* Set to 1 if right motor/encoder polarity is inverted during bench test */
#define LEFT_ENC_INVERT             0
#define RIGHT_ENC_INVERT            1

/* Motor Driver Selection: 1 = Dual AT8236 (4-PWM IN1/IN2, default), 0 = Dual TB6612FNG */
#define USE_AT8236_DRIVER           1

/* TIM4 20.0 kHz Ultrasonic Silent PWM @ 72 MHz
 * Voltage Protection for MG310 (7.4V rated, 7~13V recommended) on 3S E326S (11.1V nom / 12.6V full):
 * Hard-clamped to 68.1% duty (2450/3599 -> <=8.58V DC avg / 10.39V thermal RMS even at 12.6V full pack!) */
#define MOTOR_PWM_ARR               3599U
#define MOTOR_PWM_MAX               2450        /* 68.1% safe voltage clamp for MG310 on 3S 12V E326S pack */

/* 3S 18650 Battery Monitor on PB0 (40k + 10k 1% resistor divider -> 5.0:1 ratio) */
#define VBAT_DIVIDER_RATIO          5.0f
#define VBAT_NOMINAL_VOLTS          11.1f       /* Motors fed directly from 3S pack -> true feedforward! */
#define VBAT_UVLO_CUTOFF_VOLTS      9.75f       /* 3.25V/cell hard low-voltage warning */

/* Ganwei V3 8-Channel Grayscale Sensor Geometry (12.0 mm pitch -> [-42..+42] mm span) */
#define GRAY_NUM_CHANNELS           8U
#define GRAY_PITCH_MM               12.0f

/* ============================================================================
 * ZERO-CONFLICT PINOUT (Blue Pill STM32F103C8T6)
 * PC14/PC15 DISABLED (32.768kHz Crystal) | PA11/PA12 RESERVED (USB) | PA13/PA14 KEPT (SWD)
 * ============================================================================ */

/* Independent 5V-Tolerant I2C Bus A (FT pins PB12/PB13) -> Ganwei V3 8-Ch Grayscale Sensor */
#define GW_I2C_PORT                 GPIOB
#define GW_I2C_SCL_PIN              GPIO_Pin_12
#define GW_I2C_SDA_PIN              GPIO_Pin_13

/* Independent 3.3V I2C Bus B (PA6/PA7) -> 3x VL53L1X + 0.96" SSD1306 OLED */
#define BUS3V3_I2C_PORT             GPIOA
#define BUS3V3_I2C_SCL_PIN          GPIO_Pin_6
#define BUS3V3_I2C_SDA_PIN          GPIO_Pin_7

/* 3x VL53L1X Open-Drain XSHUT Reset Pins (PA2/PA3/PA4) - NEVER push 3.3V into 2.8V XSHUT! */
#define TOF_XSHUT_PORT              GPIOA
#define TOF_XSHUT_LEFT_PIN          GPIO_Pin_2
#define TOF_XSHUT_CENTER_PIN        GPIO_Pin_3
#define TOF_XSHUT_RIGHT_PIN         GPIO_Pin_4

/* HMI Pins */
#define LED_STATUS_PORT             GPIOC
#define LED_STATUS_PIN              GPIO_Pin_13 /* Blue Pill onboard LED (Active Low, Open-Drain) */

#define BUZZER_PORT                 GPIOB
#define BUZZER_PIN                  GPIO_Pin_14 /* Transistor-driven active buzzer module (Active Low) */

#define KEY_USER_PORT               GPIOB
#define KEY_USER_PIN                GPIO_Pin_15 /* Tactile button to GND (Internal Pull-Up) */

#endif /* __BOARD_CONFIG_CN_H */
