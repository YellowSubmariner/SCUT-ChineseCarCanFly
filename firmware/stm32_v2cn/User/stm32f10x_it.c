#include "stm32f10x_it.h"
#include "SysTick_Task.h"
#include "US100_Sonar.h"
#include "Telemetry_UART_CN.h"
#include "Motor_AT8236.h"

void NMI_Handler(void) {}

void HardFault_Handler(void)
{
    /* Fail-safe: cut all motor PWM immediately on CPU fault! */
    Motor_CoastStop();
    while (1) {}
}

void MemManage_Handler(void)  { Motor_CoastStop(); while (1) {} }
void BusFault_Handler(void)   { Motor_CoastStop(); while (1) {} }
void UsageFault_Handler(void) { Motor_CoastStop(); while (1) {} }
void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
    SysTick_Task_TickISR();
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_TXE) != RESET)
    {
        Telemetry_UART_TxISR();
    }
}

void USART3_IRQHandler(void)
{
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        uint8_t byte_in = (uint8_t)(USART_ReceiveData(USART3) & 0xFFU);
        US100_Sonar_RxISR(byte_in);
    }
}
