#ifndef __ENCODER_H
#define __ENCODER_H

#include <stdint.h>

/**
  * @file  Encoder.h
  * @brief 左右电机正交编码器测速与里程封装（TIM3/TIM4 编码器模式）。
  *
  * 硬件引脚：
  *   左编码器 A -> PA6 (TIM3_CH1)，B -> PA7 (TIM3_CH2)
  *   右编码器 A -> PB6 (TIM4_CH1)，B -> PB7 (TIM4_CH2)
  *   编码器 VCC 必须接 3.3V 轨，GND 接 GND 轨。
  *
  * 标定说明：
  *   ENCODER_COUNTS_PER_WHEEL_REV 是“车轮转一圈，定时器累计的计数（四倍频后）”。
  *   JGB520 电机常见为 11 线 × 30 减速比 × 4 倍频 = 1320；
  *   实测方法：车轮架空，手转车轮整 1 圈，读 Encoder_GetTotalLeft() 的变化量，
  *   把实测值填到本宏即可。若前进时计数变小，把对应 SIGN 改成 -1。
  */

#define ENCODER_LEFT_SIGN               (-1)   /* 左编码器方向系数：左右电机镜像安装，同向接线时左轮计数为负，故取 -1 */
#define ENCODER_RIGHT_SIGN              (+1)   /* 右编码器方向系数，只能取 +1 或 -1 */

#define ENCODER_PULSES_PER_MOTOR_REV    (11)   /* 编码器每转脉冲数（单相） */
#define ENCODER_GEAR_RATIO              (30)   /* 减速比 */
#define ENCODER_QUAD_MULTIPLIER         (4)    /* 正交四倍频 */
#define ENCODER_COUNTS_PER_WHEEL_REV    (ENCODER_PULSES_PER_MOTOR_REV * ENCODER_GEAR_RATIO * ENCODER_QUAD_MULTIPLIER)
#define ENCODER_WHEEL_DIAMETER_MM       (65.0f) /* 车轮名义直径，单位 mm */
#define ENCODER_DISTANCE_SCALE          (0.8533f) /* 里程/速度标定系数：实测地面站显示 150cm 时实地仅 128cm，128/150=0.8533，故所有计数换算出的位移与速度统一乘该系数 */
/* 标定步骤（更换车轮/电机后重做）：
 *   1) 车直线推行 100.0cm（卷尺量），记地面站 X 的变化量 Actual_cm；
 *   2) 若显示 117.0cm 而实际 100cm，则新系数 = 旧系数 × 100 / 117；
 *   3) 填回 ENCODER_DISTANCE_SCALE 重新编译，重复一次，使 100cm 推行显示 100±1cm。 */

/**
  * @brief  初始化 TIM3/TIM4 为正交编码器接口，PA6/PA7、PB6/PB7 配置为上拉输入。
  * @param  无
  * @return 无
  */
void Encoder_Init(void);

/**
  * @brief  周期采样编码器（建议每 10ms 调用一次）。
  * @param  DeltaTimeMs 距上次调用经过的毫秒数，用于把计数差换算成 mm/s，范围 1~1000。
  * @return 无
  * @note   本函数读取 TIM3/TIM4 当前计数值并清零，更新“本次计数差 / 累计计数 /
  *         本次位移 / 轮速”四个内部状态量。
  */
void Encoder_Update(uint16_t DeltaTimeMs);

/**
  * @brief  获取本次采样周期内左轮编码器计数增量（带方向，已乘 SIGN）。
  * @param  无
  * @return 左轮计数增量，正为前进方向，负为后退方向。
  */
int16_t Encoder_GetDeltaLeft(void);

/**
  * @brief  获取本次采样周期内右轮编码器计数增量（带方向，已乘 SIGN）。
  * @param  无
  * @return 右轮计数增量，正为前进方向，负为后退方向。
  */
int16_t Encoder_GetDeltaRight(void);

/**
  * @brief  获取上电以来左轮累计计数。
  * @param  无
  * @return 左轮累计计数（带方向）。
  */
int32_t Encoder_GetTotalLeft(void);

/**
  * @brief  获取上电以来右轮累计计数。
  * @param  无
  * @return 右轮累计计数（带方向）。
  */
int32_t Encoder_GetTotalRight(void);

/**
  * @brief  获取本次采样周期左轮位移。
  * @param  无
  * @return 左轮位移，单位 mm，正为前进，负为后退。
  */
float Encoder_GetDeltaLeft_mm(void);

/**
  * @brief  获取本次采样周期右轮位移。
  * @param  无
  * @return 右轮位移，单位 mm，正为前进，负为后退。
  */
float Encoder_GetDeltaRight_mm(void);

/**
  * @brief  获取左轮当前速度。
  * @param  无
  * @return 左轮线速度，单位 mm/s，带方向。
  */
float Encoder_GetSpeedLeft_mm_s(void);

/**
  * @brief  获取右轮当前速度。
  * @param  无
  * @return 右轮线速度，单位 mm/s，带方向。
  */
float Encoder_GetSpeedRight_mm_s(void);

/**
  * @brief  清空累计计数与速度状态（不改变 TIM 配置）。
  * @param  无
  * @return 无
  */
void Encoder_Reset(void);

#endif
