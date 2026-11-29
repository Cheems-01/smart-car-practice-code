#include "stm32f10x.h"

#define TIME 2500000
static volatile uint16_t tick=0;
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
		TIM_TimeBaseInitTypeDef t={0};
		NVIC_InitTypeDef n={0};
		RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
		RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

		t.TIM_Prescaler     =71;    
		t.TIM_Period       =999;   
		t.TIM_CounterMode       =TIM_CounterMode_Up;
		t.TIM_ClockDivision   =TIM_CKD_DIV1;
		n.NVIC_IRQChannel                   =TIM2_IRQn;
			n.NVIC_IRQChannelPreemptionPriority =5;
n.NVIC_IRQChannelSubPriority       =5;
n.NVIC_IRQChannelCmd    =ENABLE;           

 TIM_TimeBaseInit(TIM2,&t);
		TIM_ClearFlag(TIM2, TIM_FLAG_Update);
		TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
			NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
		NVIC_Init(&n);
		TIM_Cmd(TIM2, ENABLE);
		
		
    
    
    g.GPIO_Pin   = GPIO_Pin_2;
    g.GPIO_Mode  = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &g);

   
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
void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
    {
        tick++;                                    /* ? ??????? */
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    }
}
void uart_send_uint(uint32_t v)
{
    char buf[11];
    int i = 0;

    if (v == 0) { uart_send_byte('0'); return; }

    while (v > 0) { buf[i++] = '0' + (v % 10); v /= 10; }   /* ???? */
    while (i > 0) uart_send_byte(buf[--i]);                 /* ?????? */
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
    GPIO_ResetBits(GPIOC, GPIO_Pin_13);
    delay_loop(TIME);
    GPIO_SetBits(GPIOC, GPIO_Pin_13);
    delay_loop(TIME);

    uart_send_uint(tick);        /* ? ??,??? */
    uart_send_str("\r\n");
}
return 0;
}