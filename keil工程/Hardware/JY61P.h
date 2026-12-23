#ifndef __JY61P_H
#define __JY61P_H

#include <stdint.h>

/**
  * @file  JY61P.h
  * @brief JY61P 六轴姿态传感器串口读取封装（USART1，PA9=TX，PA10=RX）。
  *
  * 接线：JY61P 的 TX -> STM32 PA10 (USART1_RX)，JY61P 的 RX -> STM32 PA9 (USART1_TX)，
  *       JY61P VCC/GND 接 3.3V 轨/GND 轨。
  * 协议：维特智能标准协议，角度帧 0x55 0x53（11 字节），默认波特率 9600 8N1。
  *       如果模块被改成 115200，请把下面 JY61P_USART_BAUDRATE 改成 115200 并重新编译。
  */

#define JY61P_USART_BAUDRATE        9600

/**
  * @brief  初始化 USART1（PA9 复用推挽、PA10 上拉输入）并使能接收中断。
  * @param  无
  * @return 无
  */
void JY61P_Init(void);

/**
  * @brief  查询是否已经成功解析到至少一帧 JY61P 角度数据。
  * @param  无
  * @return 1 表示传感器在线且数据有效；0 表示尚未收到有效帧。
  */
uint8_t JY61P_IsOnline(void);

/**
  * @brief  读取最近一次解析出的姿态角。
  * @param  Roll  输出横滚角（度），可为 0 表示不需要该参数。
  * @param  Pitch 输出俯仰角（度），可为 0 表示不需要该参数。
  * @param  Yaw   输出航向角（度），范围约 -180~+180，可为 0 表示不需要该参数。
  * @return 无
  */
void JY61P_GetAngles(float *Roll, float *Pitch, float *Yaw);

/**
  * @brief  读取最近一次解析出的航向角（Yaw）。
  * @param  无
  * @return 航向角，单位度，范围约 -180~+180。
  */
float JY61P_GetYaw(void);

/**
  * @brief  读取最近一次解析出的横滚角（Roll）。
  * @param  无
  * @return 横滚角，单位度。
  */
float JY61P_GetRoll(void);

/**
  * @brief  读取最近一次解析出的俯仰角（Pitch）。
  * @param  无
  * @return 俯仰角，单位度。
  */
float JY61P_GetPitch(void);

#endif
