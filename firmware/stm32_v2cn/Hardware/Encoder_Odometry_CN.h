#ifndef __ENCODER_ODOMETRY_CN_H
#define __ENCODER_ODOMETRY_CN_H

#include "Board_Config_CN.h"

typedef struct {
    int32_t total_ticks_left;
    int32_t total_ticks_right;
    float   vel_left_mms;
    float   vel_right_mms;
    float   vel_body_mms;
    float   omega_rads;
    float   x_mm;
    float   y_mm;
    float   yaw_rad;
} OdometryState_t;

extern OdometryState_t g_Odom;

void Encoder_Odometry_Init(void);
void Encoder_Odometry_Update1kHz(void);
void Encoder_Odometry_ResetPose(void);

#endif
