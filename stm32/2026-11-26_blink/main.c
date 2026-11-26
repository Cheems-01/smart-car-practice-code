/**
 * 2026-11-26  STM32F103C8T6（Blue Pill）点灯练习
 *
 * 硬件：PC13 板载 LED，低电平点亮（3.3V — LED — PC13 接法）
 * 工具链：Keil MDK 5.39 + Arm Compiler 6.21 + STM32F10x_DFP 2.4.1
 * 库：标准外设库（SPL），非 HAL
 *
 * 这次练习解决了三件事：
 *   1. 第一次自己查手册写出初始化顺序：开时钟 → 配引脚 → 用到
 *   2. 搞清"宏在预处理阶段替换、函数参数在运行时生效"这两条时间线
 *   3. 用反汇编估算延时：循环体约 14 个周期/圈，2500000 圈 ≈ 0.5 s
 *
 * 已知：延时是忙等（阻塞），只适合点灯这种玩具程序；
 *      真正的工程要用 SysTick 或定时器中断，不能让主循环空转。
 */
#include "stm32f10x.h"

#define time 2500000

static void delay_loop(volatile uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++)
    {
    }
}

int main(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_13;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;

    GPIO_Init(GPIOC, &gpio);

    for (;;)
    {
        GPIO_SetBits(GPIOC, GPIO_Pin_13);
        delay_loop(time);
        GPIO_ResetBits(GPIOC, GPIO_Pin_13);
        delay_loop(time);
    }
}
