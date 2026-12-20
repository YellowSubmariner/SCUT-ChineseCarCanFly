#include "Cascade_Control_CN.h"
#include "Motor_AT8236.h"
#include "Encoder_Odometry_CN.h"
#include "Ganwei_Gray8.h"
#include "VL53L1X_TriBus_CN.h"
#include "US100_Sonar.h"
#include "Servo_ES08MD.h"
#include "Power_ADC.h"
#include "Telemetry_UART_CN.h"
#include "SysTick_Task.h"
#include <math.h>

CascadeCtrl_t g_Ctrl;

static float s_integ_l = 0.0f;
static float s_integ_r = 0.0f;
static uint32_t s_state_enter_ms = 0U;
static int8_t s_bypass_dir = 1;
static float s_entry_yaw = 0.0f;
static float s_entry_x = 0.0f;
static float s_entry_y = 0.0f;
static uint16_t s_uvlo_ms = 0U;
static uint16_t s_stall_ms = 0U;
static uint8_t  s_cross_cnt = 0U;

static float wrap_pi(float a)
{
    while (a > 3.14159265f) a -= 6.28318531f;
    while (a < -3.14159265f) a += 6.28318531f;
    return a;
}

static void reset_integrators(void)
{
    s_integ_l = 0.0f;
    s_integ_r = 0.0f;
    s_stall_ms = 0U;
    s_cross_cnt = 0U;
    g_Ctrl.target_vel_left_mms = 0.0f;
    g_Ctrl.target_vel_right_mms = 0.0f;
}

void Cascade_Control_Init(void)
{
    g_Ctrl.state = NAV_STANDBY;
    g_Ctrl.allow_auto_bypass = true;
    g_Ctrl.kp_vel = 3.2f;
    g_Ctrl.ki_vel = 24.0f;
    g_Ctrl.kp_line = 0.082f;
    g_Ctrl.kd_line = 0.0042f;
    g_Ctrl.max_straight_mms = 620.0f; /* Wheeltec MG310 + Ø48mm wheel (~1000mm/s @ 7.4V, ~1500mm/s @ 11.1V): huge torque/speed headroom at <=68% PWM! */
    g_Ctrl.min_corner_mms = 340.0f;
    reset_integrators();
}

void Cascade_StartAutoCalibration(void)
{
    Ganwei_Gray8_CalibReset();
    reset_integrators();
    s_state_enter_ms = Millis();
    g_Ctrl.state = NAV_AUTO_CALIBRATE;
    HMI_Beep(180U);
}

void Cascade_ToggleRunStop(void)
{
    if (g_Ctrl.state == NAV_STANDBY || g_Ctrl.state == NAV_UVLO_LOCKOUT ||
        g_Ctrl.state == NAV_STALL_FAULT || g_Ctrl.state == NAV_FINISH_STOPPED)
    {
        s_uvlo_ms = 0U;
        reset_integrators();
        Encoder_Odometry_ResetPose();
        Servo_ES08MD_SetPanDeg(0.0f);
        g_Ctrl.state = NAV_LINE_TRACK;
        HMI_Beep(100U);
    }
    else
    {
        reset_integrators();
        Motor_ActiveBrake();
        g_Ctrl.state = NAV_STANDBY;
        HMI_Beep(100U);
    }
}

void Cascade_UpdateInnerVelocity1kHz(void)
{
    Encoder_Odometry_Update1kHz();
    Power_ADC_Update1kHz();

    /* Sustained 3S Li-ion battery UVLO protection (<9.75V for >1.5s when divider populated) */
    if (g_VbatVolts > 5.0f && g_VbatVolts < VBAT_UVLO_CUTOFF_VOLTS)
    {
        if (++s_uvlo_ms >= 1500U && g_Ctrl.state != NAV_STANDBY && g_Ctrl.state != NAV_FINISH_STOPPED)
        {
            g_Ctrl.state = NAV_UVLO_LOCKOUT;
            reset_integrators();
            Motor_CoastStop();
            return;
        }
    }
    else
    {
        s_uvlo_ms = 0U;
    }

    if (g_Ctrl.state == NAV_STANDBY || g_Ctrl.state == NAV_UVLO_LOCKOUT || g_Ctrl.state == NAV_STALL_FAULT)
    {
        Motor_CoastStop();
        return;
    }

    if (g_Ctrl.state == NAV_FINISH_STOPPED)
    {
        /* Keep hard active short-circuit brake engaged as an electronic handbrake (zero battery draw at v=0;
         * prevents premature release on brief tire lockup slip or slight track slope rolling past finish line!) */
        Motor_ActiveBrake();
        return;
    }

    if (g_Ctrl.state == NAV_OBSTACLE_HOLD && fabsf(g_Odom.vel_body_mms) < 25.0f)
    {
        Motor_ActiveBrake();
        return;
    }

    float err_l = g_Ctrl.target_vel_left_mms - g_Odom.vel_left_mms;
    float err_r = g_Ctrl.target_vel_right_mms - g_Odom.vel_right_mms;

    s_integ_l += err_l * (g_Ctrl.ki_vel * 0.001f);
    s_integ_r += err_r * (g_Ctrl.ki_vel * 0.001f);
    if (s_integ_l > 1400.0f) s_integ_l = 1400.0f;
    if (s_integ_l < -1400.0f) s_integ_l = -1400.0f;
    if (s_integ_r > 1400.0f) s_integ_r = 1400.0f;
    if (s_integ_r < -1400.0f) s_integ_r = -1400.0f;

    /* Calibrated feedforward for Wheeltec MG310 (1:20, 500RPM@7.4V -> ~1880mm/s theoretical no-load @11.1V;
     * loaded slope ~1480mm/s per full duty -> 3599 / 1480 ~= 2.43) */
    float u_l = g_Ctrl.target_vel_left_mms * 2.43f + g_Ctrl.kp_vel * err_l + s_integ_l;
    float u_r = g_Ctrl.target_vel_right_mms * 2.43f + g_Ctrl.kp_vel * err_r + s_integ_r;

    float vbat = (g_VbatVolts > 7.5f) ? g_VbatVolts : VBAT_NOMINAL_VOLTS;
    float bus_scale = VBAT_NOMINAL_VOLTS / vbat;

    int32_t pwm_l = (int32_t)(u_l * bus_scale);
    int32_t pwm_r = (int32_t)(u_r * bus_scale);

    if (pwm_l > (int32_t)MOTOR_PWM_MAX) pwm_l = (int32_t)MOTOR_PWM_MAX;
    if (pwm_l < -(int32_t)MOTOR_PWM_MAX) pwm_l = -(int32_t)MOTOR_PWM_MAX;
    if (pwm_r > (int32_t)MOTOR_PWM_MAX) pwm_r = (int32_t)MOTOR_PWM_MAX;
    if (pwm_r < -(int32_t)MOTOR_PWM_MAX) pwm_r = -(int32_t)MOTOR_PWM_MAX;

    /* Full-speed-range software stall protection (protects MG310 <=2.0A stall motor on 6A AT8236):
     * Covers BOTH high-speed (>1650 PWM) AND low-speed/turn-in/calibration stalls (PI integrator saturated >=1350)
     * when encoder reads <25 mm/s for 600 ms -> cuts PWM safely! */
    bool stalled_l = ((pwm_l > 1650 || pwm_l < -1650 || fabsf(s_integ_l) >= 1350.0f) && (fabsf(g_Odom.vel_left_mms) < 25.0f));
    bool stalled_r = ((pwm_r > 1650 || pwm_r < -1650 || fabsf(s_integ_r) >= 1350.0f) && (fabsf(g_Odom.vel_right_mms) < 25.0f));
    if (stalled_l || stalled_r)
    {
        if (++s_stall_ms >= 600U)
        {
            g_Ctrl.state = NAV_STALL_FAULT;
            reset_integrators();
            Motor_CoastStop();
            HMI_Beep(400U);
            return;
        }
    }
    else
    {
        s_stall_ms = 0U;
    }

    Motor_SetPWM((int16_t)pwm_l, (int16_t)pwm_r);
}

void Cascade_UpdateOuterLine250Hz(void)
{
    if (g_Ctrl.state == NAV_AUTO_CALIBRATE)
    {
        uint32_t dt = Millis() - s_state_enter_ms;
        Ganwei_Gray8_CalibStep();
        /* Safe gentle ±75 mm/s pivot sweep (~±28 deg) so sensor array cleanly crosses line */
        if (dt < 600U)
        {
            g_Ctrl.target_vel_left_mms = -75.0f;
            g_Ctrl.target_vel_right_mms = 75.0f;
        }
        else if (dt < 1800U)
        {
            g_Ctrl.target_vel_left_mms = 75.0f;
            g_Ctrl.target_vel_right_mms = -75.0f;
        }
        else if (dt < 2400U)
        {
            g_Ctrl.target_vel_left_mms = -75.0f;
            g_Ctrl.target_vel_right_mms = 75.0f;
        }
        else
        {
            reset_integrators();
            g_Ctrl.state = NAV_STANDBY;
            HMI_Beep(250U);
        }
        return;
    }

    Ganwei_Gray8_Update250Hz();

#if STOP_ON_CROSSBAR_FINISH
    /* Arm finish-line emergency handbrake across ALL active driving states (LINE_TRACK AND BYPASS_TURN_OUT/PASS_SIDE/REJOIN)
     * so a late Stage-4 obstacle bypass can NEVER skip the 20mm finish crossbar and forfeit the +20 pt stop bonus!
     * Uses >=5/8ch dark + 2-tick (8ms) debounce with hysteresis decay -> reliably catches 20mm crossbar even at 15 deg yaw! */
    bool active_drive = (g_Ctrl.state == NAV_LINE_TRACK ||
                         g_Ctrl.state == NAV_BYPASS_TURN_OUT ||
                         g_Ctrl.state == NAV_BYPASS_PASS_SIDE ||
                         g_Ctrl.state == NAV_BYPASS_REJOIN);
    if (active_drive)
    {
        float odo_dist_mm = 0.5f * ((float)g_Odom.total_ticks_left + (float)g_Odom.total_ticks_right) * MM_PER_ENCODER_COUNT;
        if (g_Gray.cross_bar && odo_dist_mm >= FINISH_LINE_MIN_DIST_MM)
        {
            if (++s_cross_cnt >= 2U)
            {
                reset_integrators();
                Motor_ActiveBrake();
                g_Ctrl.state = NAV_FINISH_STOPPED;
                HMI_Beep(300U);
                return;
            }
        }
        else if (s_cross_cnt > 0U)
        {
            s_cross_cnt--;
        }
    }
    else
    {
        /* Clear debounce accumulator when halted/holding (e.g. NAV_OBSTACLE_HOLD) so stale counts never persist */
        s_cross_cnt = 0U;
    }
#endif

    if (g_Ctrl.state != NAV_LINE_TRACK) return;

    /* On normal intersections / start crossbars, hold straight (zero yaw) briefly instead of halting */
    float pos_err = g_Gray.cross_bar ? 0.0f : g_Gray.pos_error_mm;
    float d_pos   = g_Gray.cross_bar ? 0.0f : g_Gray.d_pos_mms;
    float omega_cmd = g_Ctrl.kp_line * pos_err + g_Ctrl.kd_line * d_pos;

    float err_ratio = fabsf(pos_err) / 36.0f;
    if (err_ratio > 1.0f) err_ratio = 1.0f;
    float v_base = g_Ctrl.max_straight_mms - err_ratio * (g_Ctrl.max_straight_mms - g_Ctrl.min_corner_mms);

    uint16_t min_side = (g_ToF.dist_left_mm < g_ToF.dist_right_mm) ? g_ToF.dist_left_mm : g_ToF.dist_right_mm;
    if (min_side < 260U && v_base > 380.0f) v_base = 380.0f;

    float dv = 0.5f * TRACK_WIDTH_MM * omega_cmd;
    g_Ctrl.target_vel_left_mms = v_base - dv;
    g_Ctrl.target_vel_right_mms = v_base + dv;
}

void Cascade_UpdateObstacle50Hz(void)
{
    VL53L1X_TriBus_Update50Hz();
    US100_Sonar_Trigger50Hz();

    uint16_t front_mm = g_ToF.dist_center_mm;
    if (g_Sonar.valid && g_Sonar.distance_mm < front_mm)
    {
        front_mm = g_Sonar.distance_mm;
    }

    switch (g_Ctrl.state)
    {
        case NAV_LINE_TRACK:
            if (front_mm < 230U)
            {
                HMI_Beep(120U);
                s_state_enter_ms = Millis();
                if (!g_Ctrl.allow_auto_bypass)
                {
                    g_Ctrl.target_vel_left_mms = 0.0f;
                    g_Ctrl.target_vel_right_mms = 0.0f;
                    g_Ctrl.state = NAV_OBSTACLE_HOLD;
                }
                else
                {
                    s_bypass_dir = (g_ToF.dist_left_mm >= g_ToF.dist_right_mm) ? 1 : -1;
                    s_entry_yaw = g_Odom.yaw_rad;
                    s_entry_x = g_Odom.x_mm;
                    s_entry_y = g_Odom.y_mm;
                    Servo_ES08MD_SetPanDeg((float)(-s_bypass_dir) * 55.0f);
                    g_Ctrl.state = NAV_BYPASS_TURN_OUT;
                }
            }
            break;

        case NAV_OBSTACLE_HOLD:
            g_Ctrl.target_vel_left_mms = 0.0f;
            g_Ctrl.target_vel_right_mms = 0.0f;
            if (front_mm > 300U) g_Ctrl.state = NAV_LINE_TRACK;
            break;

        case NAV_BYPASS_TURN_OUT:
        {
            float dyaw = wrap_pi(g_Odom.yaw_rad - s_entry_yaw);
            g_Ctrl.target_vel_left_mms = 220.0f - (float)s_bypass_dir * 160.0f;
            g_Ctrl.target_vel_right_mms = 220.0f + (float)s_bypass_dir * 160.0f;
            if (fabsf(dyaw) >= 0.82f)
            {
                s_state_enter_ms = Millis();
                g_Ctrl.state = NAV_BYPASS_PASS_SIDE;
            }
            break;
        }

        case NAV_BYPASS_PASS_SIDE:
        {
            float dx = g_Odom.x_mm - s_entry_x;
            float dy = g_Odom.y_mm - s_entry_y;
            g_Ctrl.target_vel_left_mms = 310.0f + (float)s_bypass_dir * 70.0f;
            g_Ctrl.target_vel_right_mms = 310.0f - (float)s_bypass_dir * 70.0f;
            if (sqrtf(dx * dx + dy * dy) > 310.0f) g_Ctrl.state = NAV_BYPASS_REJOIN;
            break;
        }

        case NAV_BYPASS_REJOIN:
        {
            float target_h = wrap_pi(s_entry_yaw - (float)s_bypass_dir * 0.52f);
            float herr = wrap_pi(target_h - g_Odom.yaw_rad);
            float turn = herr * 210.0f;
            g_Ctrl.target_vel_left_mms = 290.0f - turn;
            g_Ctrl.target_vel_right_mms = 290.0f + turn;

            if (g_Gray.line_detected && fabsf(g_Gray.pos_error_mm) < 24.0f)
            {
                Servo_ES08MD_SetPanDeg(0.0f);
                HMI_Beep(80U);
                g_Ctrl.state = NAV_LINE_TRACK;
            }
            break;
        }

        default:
            break;
    }
}
