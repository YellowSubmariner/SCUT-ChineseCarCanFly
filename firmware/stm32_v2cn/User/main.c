#include "stm32f10x.h"
#include "Delay.h"
#include "SysTick_Task.h"
#include "I2C_DualBus.h"
#include "Motor_AT8236.h"
#include "Encoder_Odometry_CN.h"
#include "Ganwei_Gray8.h"
#include "VL53L1X_TriBus_CN.h"
#include "US100_Sonar.h"
#include "Servo_ES08MD.h"
#include "Power_ADC.h"
#include "OLED_SSD1306.h"
#include "Telemetry_UART_CN.h"
#include "Cascade_Control_CN.h"

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    Delay_Init();
    SysTick_Task_Init();
    HMI_Init();
    Telemetry_UART_Init();
    I2C_DualBus_Init();

    OLED_Init();
    OLED_ShowString(0U, 0U, "V2-CN BOOTING...");

    Power_ADC_Init();
    Motor_AT8236_Init();
    Encoder_Odometry_Init();
    Ganwei_Gray8_Init();
    VL53L1X_TriBus_Init();
    US100_Sonar_Init();
    Servo_ES08MD_Init();
    Cascade_Control_Init();

    HMI_Beep(120U);

    uint8_t hmi_10ms_div = 0U;
    while (1)
    {
        /* Priority 1: Catch up every 1kHz velocity tick cleanly (zero dropped beats) */
        while (g_Sched.ticks_1khz > 0U)
        {
            g_Sched.ticks_1khz--;
            Cascade_UpdateInnerVelocity1kHz();
            if (++hmi_10ms_div >= 10U)
            {
                hmi_10ms_div = 0U;
                HMI_Update10ms();
            }
        }
        /* Priority 2: 250Hz Ganwei 8-ch grayscale + outer PD */
        if (g_Sched.flag_250hz)
        {
            g_Sched.flag_250hz = false;
            Cascade_UpdateOuterLine250Hz();
        }
        /* Priority 3: 50Hz ToF/Sonar fusion + 4-char micro-sliced OLED (<0.9ms) */
        if (g_Sched.flag_50hz)
        {
            g_Sched.flag_50hz = false;
            Cascade_UpdateObstacle50Hz();
            HMI_UpdateOLED_Sliced50Hz();
        }
        /* Priority 4: 10Hz non-blocking interrupt-driven telemetry (<0.02ms) */
        if (g_Sched.flag_10hz)
        {
            g_Sched.flag_10hz = false;
            Telemetry_SendFrame10Hz();
        }
    }
}
