#ifndef __TIMER_H
#define __TIMER_H

#include <stdint.h>

/**
  * @brief  初始化系统 1ms 时基定时器（TIM1 更新中断）。
  * @param  无
  * @return 无
  * @note   TIM1 配置为 72MHz/72=1MHz 计数，ARR=999，每 1ms 产生一次更新中断。
  *         本工程中 TIM2 用于电机 PWM，TIM3/TIM4 用于编码器，因此选用 TIM1 做系统时基。
  */
void Timer_Init(void);

/**
  * @brief  获取系统上电以来的毫秒计数值。
  * @param  无
  * @return 当前毫秒计数（uint32_t，约 49.7 天溢出一次，比较时请使用无符号差值）。
  */
uint32_t Timer_GetTick_ms(void);

#endif
