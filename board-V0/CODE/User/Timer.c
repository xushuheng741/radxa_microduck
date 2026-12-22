#include "ch32v20x_tim.h"
#include "Timer.h"

/* 定时器每次更新中断代表 1 毫秒，Start_Time 用于轮询超时判断。 */
volatile u32 Start_Time = 0;

void Timer_Init(u16 arr, u16 psc)
{
    NVIC_InitTypeDef NVIC_InitStructure = {0};
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    TIM_TimeBaseInitStructure.TIM_Period = arr - 1;
    TIM_TimeBaseInitStructure.TIM_Prescaler = psc - 1;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

    TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

    NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}

void Timer_Init_1ms(void)
{
    u16 prescaler;

    /* 将 TIM1 的计数频率分频到 1 MHz，再计数 1000 次得到 1 ms。 */
    prescaler = (u16)(SystemCoreClock / 1000000u);
    if(prescaler == 0)
    {
        prescaler = 1;
    }
    Timer_Init(1000, prescaler);
}

void TIM1_UP_IRQHandler(void)
    __attribute__((interrupt("WCH-Interrupt-fast")));

void TIM1_UP_IRQHandler(void)
{
    if(TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET)
    {
        Start_Time++;
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    }
}