#include "US100_Sonar.h"

US100State_t g_Sonar = {4500U, 25, false};

typedef enum {
    SONAR_IDLE = 0,
    SONAR_WAIT_DIST_MSB,
    SONAR_WAIT_DIST_LSB,
    SONAR_WAIT_TEMP
} SonarRxPhase_t;

static volatile SonarRxPhase_t s_phase = SONAR_IDLE;
static volatile uint8_t s_msb = 0U;
static uint8_t s_cycle_cnt = 0U;

void US100_Sonar_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    /* PB10 -> USART3_TX, PB11 -> USART3_RX (US-100 with UART Jumper Installed: 9600 8N1) */
    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_11;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &gpio);

    USART_StructInit(&usart);
    usart.USART_BaudRate = 9600U;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART3, &usart);

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel = USART3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2U;
    nvic.NVIC_IRQChannelSubPriority = 1U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART3, ENABLE);
}

void US100_Sonar_Trigger50Hz(void)
{
    /* Trigger every other 50Hz tick -> 25Hz clean acoustic ping (avoids room echo overlap) */
    s_cycle_cnt++;
    if ((s_cycle_cnt & 0x01U) != 0U)
    {
        return;
    }

    /* Clear stale distance if previous ping timed out (>40ms no echo) so old glass readings never stick! */
    if (s_phase == SONAR_WAIT_DIST_MSB || s_phase == SONAR_WAIT_DIST_LSB)
    {
        g_Sonar.valid = false;
        g_Sonar.distance_mm = 4500U;
    }

    if ((s_cycle_cnt % 50U) == 0U)
    {
        /* Request onboard temperature compensation sensor (0x50 -> returns Temp + 45) */
        s_phase = SONAR_WAIT_TEMP;
        USART_SendData(USART3, 0x50U);
    }
    else
    {
        /* Request 16-bit temperature-compensated mm range (0x55 -> returns MSB, LSB) */
        s_phase = SONAR_WAIT_DIST_MSB;
        USART_SendData(USART3, 0x55U);
    }
}

void US100_Sonar_RxISR(uint8_t rx_byte)
{
    switch (s_phase)
    {
        case SONAR_WAIT_DIST_MSB:
            s_msb = rx_byte;
            s_phase = SONAR_WAIT_DIST_LSB;
            break;

        case SONAR_WAIT_DIST_LSB:
        {
            uint16_t mm = (uint16_t)(((uint16_t)s_msb << 8U) | rx_byte);
            if (mm >= 20U && mm <= 4500U)
            {
                g_Sonar.distance_mm = mm;
                g_Sonar.valid = true;
            }
            s_phase = SONAR_IDLE;
            break;
        }

        case SONAR_WAIT_TEMP:
            g_Sonar.ambient_temp_c = (int8_t)((int16_t)rx_byte - 45);
            s_phase = SONAR_IDLE;
            break;

        default:
            s_phase = SONAR_IDLE;
            break;
    }
}
