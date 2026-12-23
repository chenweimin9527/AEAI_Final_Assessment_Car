#ifndef __ODOMETRY_H
#define __ODOMETRY_H

#include <stdint.h>

/**
  * @file  Odometry.h
  * @brief 小车航位推算（里程计）封装：由编码器位移 + JY61P 航向角推算位置。
  *
  * 坐标定义（以小车每次 Odometry_Init/Reset 时车头朝向为 +X 轴）：
  *   X 轴：车头正前方，单位 mm；
  *   Y 轴：车头左侧，单位 mm；
  *   Yaw：航向角，绕竖直轴逆时针为正，单位度；上电第一次收到 JY61P 数据时记为 0°。
  * 位置更新公式：ds=(dL+dR)/2，X+=ds*cos(Yaw)，Y+=ds*sin(Yaw)。
  */

/**
  * @brief  初始化里程计状态：位置清零，航向零点等待第一次 JY61P 有效数据时捕获。
  * @param  无
  * @return 无
  */
void Odometry_Init(void);

/**
  * @brief  用最近一次编码器增量与当前航向更新小车位置，建议每 10ms 调用一次。
  * @param  无
  * @return 无
  * @note   调用前需要先执行 Encoder_Update()；若 JY61P 尚未收到有效帧，本函数不更新位置。
  */
void Odometry_Update(void);

/**
  * @brief  获取当前 X 坐标。
  * @param  无
  * @return X 坐标，单位 mm，向前为正。
  */
float Odometry_GetX_mm(void);

/**
  * @brief  获取当前 Y 坐标。
  * @param  无
  * @return Y 坐标，单位 mm，向左为正。
  */
float Odometry_GetY_mm(void);

/**
  * @brief  获取当前航向角（相对上电时的车头方向）。
  * @param  无
  * @return 航向角，单位度，范围 -180~+180，逆时针为正。
  */
float Odometry_GetYaw_deg(void);

/**
  * @brief  重置里程计：位置清零，下一次收到 JY61P 数据时重新把当前朝向记为 0°。
  * @param  无
  * @return 无
  */
void Odometry_Reset(void);

#endif
