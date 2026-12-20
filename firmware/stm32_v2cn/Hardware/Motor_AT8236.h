#ifndef __MOTOR_AT8236_H
#define __MOTOR_AT8236_H

#include "Board_Config_CN.h"

void Motor_AT8236_Init(void);
void Motor_SetPWM(int16_t left_pwm, int16_t right_pwm);
void Motor_ActiveBrake(void);
void Motor_CoastStop(void);

#endif
