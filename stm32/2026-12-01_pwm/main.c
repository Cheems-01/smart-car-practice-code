#include "stm32f10x.h"

#define TIME 20000
static volatile uint16_t tick=0;
static void delay_loop(volatile uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++)
    {
    }
}
void tim3_pwm_init(void)
{
    GPIO_InitTypeDef g = {0};
    TIM_TimeBaseInitTypeDef t = {0};
    TIM_OCInitTypeDef oc = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    g.GPIO_Pin   = GPIO_Pin_6;
    g.GPIO_Mode  = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &g);

    t.TIM_Prescaler     = 71;
    t.TIM_Period        = 999;
    t.TIM_CounterMode   = TIM_CounterMode_Up;
    t.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &t);

    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 500;              
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(TIM3, &oc);
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, ENABLE);

    TIM_Cmd(TIM3, ENABLE);
}
void uart2_init(void)
{
	//jiegouti
    GPIO_InitTypeDef  g = {0};
    USART_InitTypeDef u = {0};
		TIM_TimeBaseInitTypeDef t={0};
		NVIC_InitTypeDef n={0};

		//kaishizhong
		RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
		RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
	
		//chushihua
	
	
	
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
//hanshu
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
void adc1_init(void)
{
	GPIO_InitTypeDef g={0};
	ADC_InitTypeDef a={0};
		RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA|RCC_APB2Periph_ADC1,ENABLE);
		RCC_ADCCLKConfig(RCC_PCLK2_Div6);
	g.GPIO_Pin=GPIO_Pin_0;
	g.GPIO_Mode=GPIO_Mode_AIN;
	a.ADC_Mode=ADC_Mode_Independent;
		a.ADC_ScanConvMode=DISABLE;
		a.ADC_ContinuousConvMode=DISABLE;
		a.ADC_ExternalTrigConv=ADC_ExternalTrigConv_None;
		a.ADC_DataAlign=ADC_DataAlign_Right;
		a.ADC_NbrOfChannel=1;
		ADC_Init(ADC1, &a);
		GPIO_Init(GPIOA,&g);
		ADC_Cmd(ADC1,ENABLE);
		ADC_TempSensorVrefintCmd(ENABLE);
		ADC_ResetCalibration(ADC1);
		while(ADC_GetResetCalibrationStatus(ADC1));
		ADC_StartCalibration(ADC1);
		while(ADC_GetCalibrationStatus(ADC1));
}
uint16_t adc_read(uint8_t ch)
{
		ADC_RegularChannelConfig(ADC1, ch, 1, ADC_SampleTime_239Cycles5);
			ADC_SoftwareStartConvCmd(ADC1, ENABLE);
			while (!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC));   // ?????
			return ADC_GetConversionValue(ADC1);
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
		
		adc1_init();
		tim3_pwm_init();


   for (;;)
{
    uint16_t light = adc_read(ADC_Channel_0);    
    uint16_t vref  = adc_read(ADC_Channel_17);   

    uart_send_str("light = ");
    uart_send_uint(light);
    uart_send_str("  (");
    uart_send_uint((uint32_t)light * 3300 / 4096);
    uart_send_str(" mV)   vrefint = ");
    uart_send_uint(vref);
    uart_send_str("\r\n");
		static int16_t ccr = 0;
		static int8_t  dir = 1;

		ccr += dir*5;
		if (ccr >= 1000) { ccr = 1000; dir = -1; }
		if (ccr <= 0)    { ccr = 0;    dir = 1;  }
		TIM_SetCompare1(TIM3, ccr);

    delay_loop(TIME);
}
	


}