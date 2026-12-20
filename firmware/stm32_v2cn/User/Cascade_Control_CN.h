#ifndef __CASCADE_CONTROL_CN_H
#define __CASCADE_CONTROL_CN_H

#include "Board_Config_CN.h"

/* SCUT Competition Finish-Line Stop (20 pts bonus if rear projection does NOT pass finish line!):
 * Set STOP_ON_CROSSBAR_FINISH = 1 for official competition runs (gated by FINISH_LINE_MIN_DIST_MM
 * so start crossbar never triggers false stops; armed across BOTH LINE_TRACK and BYPASS states!).
 * Field-tune FINISH_LINE_MIN_DIST_MM to ~0.75 * measured track length during practice (set STOP_ON_CROSSBAR_FINISH 0 for short loops). */
#define STOP_ON_CROSSBAR_FINISH  1
#define FINISH_LINE_MIN_DIST_MM  3500.0f

typedef enum {
    NAV_STANDBY = 0,
    NAV_AUTO_CALIBRATE,
    NAV_LINE_TRACK,
    NAV_OBSTACLE_HOLD,
    NAV_BYPASS_TURN_OUT,
    NAV_BYPASS_PASS_SIDE,
    NAV_BYPASS_REJOIN,
    NAV_UVLO_LOCKOUT,
    NAV_STALL_FAULT,
    NAV_FINISH_STOPPED
} NavState_t;

typedef struct {
    NavState_t state;
    bool       allow_auto_bypass;
    float      kp_vel;
    float      ki_vel;
    float      kp_line;
    float      kd_line;
    float      max_straight_mms;
    float      min_corner_mms;
    float      target_vel_left_mms;
    float      target_vel_right_mms;
} CascadeCtrl_t;

extern CascadeCtrl_t g_Ctrl;

void Cascade_Control_Init(void);
void Cascade_ToggleRunStop(void);
void Cascade_StartAutoCalibration(void);
void Cascade_UpdateInnerVelocity1kHz(void);
void Cascade_UpdateOuterLine250Hz(void);
void Cascade_UpdateObstacle50Hz(void);

#endif
