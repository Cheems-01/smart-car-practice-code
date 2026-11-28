#include "stm32f10x.h"

#define TIME 2500000

static void delay_loop(volatile uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++)
    {
    }
}

void uart2_init(void)
{
    GPIO_InitTypeDef  g = {0};
    USART_InitTypeDef u = {0};

    /* PA2/PA3 ? GPIOA(APB2),USART2 ? APB1 棗 ???????????? */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    /* PA2 = USART2_TX,???? */
    g.GPIO_Pin   = GPIO_Pin_2;
    g.GPIO_Mode  = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &g);

    /* PA3 = USART2_RX,???? */
    g.GPIO_Pin  = GPIO_Pin_3;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &g);

    u.USART_BaudRate            = 115200;
    u.USART_WordLength          = USART_WordLength_8b;
    u.USART_StopBits            = USART_StopBits_1;
    u.USART_Parity              = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &u);

    USART_Cmd(USART2, ENABLE);
}

void uart_send_byte(uint8_t b)
{
    USART_SendData(USART2, b);
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
}

void uart_send_str(const char *s)
{
    while (*s) uart_send_byte(*s++);
}

int main(void)
{
    GPIO_InitTypeDef gpio = {0};

    uart2_init();

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    gpio.GPIO_Pin   = GPIO_Pin_13;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOC, &gpio);

    uart_send_str("Hello from USART2\r\n");

    for (;;)
    {
        
        delay_loop(TIME);                     /* 0.5 s */

        
        uart_send_str("tick\r\n");            /* ????? */

        delay_loop(TIME);                     /* ? 0.5 s */
    }
}