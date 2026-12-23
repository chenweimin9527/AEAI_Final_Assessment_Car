#ifndef __TELEMETRY_H
#define __TELEMETRY_H

#include <stdint.h>

/**
  * @file  Telemetry.h
  * @brief 小车状态遥测上报封装（通过 HC-05/Serial 发送 ASCII 文本帧）。
  *
  * 上报帧格式（每 100ms 一帧，\n 结尾，字段间用逗号分隔）：
  *   $T,<tick_ms>,<x_mm>,<y_mm>,<yaw_centi_deg>,<vL_mm_s>,<vR_mm_s>,<mode>,<roll_centi_deg>,<pitch_centi_deg>\n
  * 示例：
  *   $T,12345,1500,-250,4530,320,318,1,-85,42
  * 字段含义：
  *   tick_ms      系统毫秒计数
  *   x_mm,y_mm    小车位置，单位 mm（X 向前，Y 向左）
  *   yaw_centi_deg 航向角 × 100（度，逆时针为正）
  *   vL_mm_s,vR_mm_s 左右轮线速度，单位 mm/s
  *   mode         运动模式：0 停止，1 前进，2 后退，3 左转，4 右转，5 导航
  *   roll_centi_deg,pitch_centi_deg 横滚/俯仰角 × 100（度，来自 JY61P）
  * 说明：前 8 个字段与旧版一致，末尾追加 roll/pitch；旧地面站忽略后两个字段仍可正常解析。
  */

/**
  * @brief  初始化遥测模块（目前无需额外硬件，仅保留初始化接口）。
  * @param  无
  * @return 无
  */
void Telemetry_Init(void);

/**
  * @brief  立即组帧并通过 Serial 发送一帧遥测数据（非阻塞，写入发送环形缓冲）。
  * @param  无
  * @return 无
  * @note   建议在 main 主循环中每 100ms 调用一次。
  */
void Telemetry_Send(void);

#endif
