#ifndef __TIMER_H
#define __TIMER_H

#include "ch32v20x.h"

extern volatile u32 Start_Time;

void Timer_Init(u16 arr, u16 psc);
void Timer_Init_1ms(void);
void TIM1_UP_IRQHandler(void);

#endif