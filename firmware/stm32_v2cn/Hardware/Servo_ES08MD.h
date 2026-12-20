#ifndef __SERVO_ES08MD_H
#define __SERVO_ES08MD_H

#include "Board_Config_CN.h"

void Servo_ES08MD_Init(void);
/* Angle in degrees: 0.0f = Straight Ahead, +85.0f = Left, -85.0f = Right */
void Servo_ES08MD_SetPanDeg(float deg_yaw);

#endif /* __SERVO_ES08MD_H */
