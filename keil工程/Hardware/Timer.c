#include "stm32f10x.h"
#include "Timer.h"

static volatile uint32_t s_TickMs = 0;

/**
  * @brief  初始化 TIM1 为 1ms 系统时基。
  * @param  无
  * @return 无
  */
void Timer_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    /* 72MHz / (71 + 1) = 1MHz，计数 1000 次 = 1ms */
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period = 1000 - 1;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 72 - 1;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);

    TIM_ClearFlag(TIM1, TIM_FLAG_Update);
    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_Cmd(TIM1, ENABLE);
}

/**
  * @brief  TIM1 更新中断服务函数，每 1ms 将毫秒计数加一。
  * @param  无
  * @return 无
  */
void TIM1_UP_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET)
    {
        s_TickMs++;
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    }
}

/**
  * @brief  获取系统毫秒计数。
  * @param  无
  * @return 当前毫秒计数值
  */
uint32_t Timer_GetTick_ms(void)
{
    return s_TickMs;
}
