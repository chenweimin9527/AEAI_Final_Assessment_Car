#ifndef __SERVO_H
#define __SERVO_H

#include <stdint.h>

/**
  * @file  Servo.h
  * @brief MC520/JGB520 直流减速电机驱动（L298N）封装。
  *
  * 硬件引脚（与整车接线一致）：
  *   ENA -> PA0 (TIM2_CH1，左轮 PWM)
  *   ENB -> PA1 (TIM2_CH2，右轮 PWM)
  *   IN1 -> PB12，IN2 -> PB13（左电机方向）
  *   IN3 -> PB14，IN4 -> PB15（右电机方向）
  *
  * 使用前必须拔掉 L298N 上的 ENA/ENB 跳线帽，由 PA0/PA1 输出 PWM。
  *
  * 停车制动策略（纯软件实现，不改硬件接线）：
  *   1) 短时反接制动：Servo_Stop() 检测到某一轮仍在滚动时，对该轮短暂施加反向驱动，
  *      用反向电磁力矩快速消耗动能；脉冲期间一旦实测轮速沿原方向降到
  *      SERVO_BRAKE_DONE_MM_S 以下（或已经反向），立即提前结束脉冲。
  *      轮子本来已静止（实测 |轮速| <= SERVO_BRAKE_TRIGGER_MM_S）则跳过反接。
  *   2) 高边短接制动保持：反接脉冲结束后（或本来静止时），IN1~IN4 全部高电平、
  *      ENA/ENB 100% 占空比，电机两端经上桥臂/续流二极管短接，持续驻车，
  *      防止停车后被万向轮带偏。
  *   由 Servo_Stop() 启动、主循环每 10ms 调用 Servo_BrakeTask() 推进状态机。
  */

/**
  * @brief 右电机方向是否取反。
  *        0：右电机两根动力线已按标准接法对调，IN3 高电平为正转（标准真值表）；
  *           此时前进 = IN1=1,IN2=0,IN3=1,IN4=0。
  *        1：右电机保持实测接法（IN4 高电平为正转）；
  *           此时前进 = IN1=1,IN2=0,IN3=0,IN4=1。
  * @note  改硬件接线后只改这一个宏即可，不用改控制代码。
  */
#define SERVO_RIGHT_DIR_INVERT      0

/**
  * @brief  电机最小启动占空比（%），用于死区补偿。
  * @note   实测低速占空比（如 50%）时电机可能因静摩擦与 L298N 压降无法起动。
  *         非零速度参数会映射到 SERVO_START_DUTY_PERCENT ~ 100% 的占空比；
  *         0 仍为 0。电池电压低/负载重或仍不起步时调大（如 65~70），
  *         电量充足后想低速更平顺可调小（如 50）。
  */
#define SERVO_START_DUTY_PERCENT    60

/**
  * @brief  短时反接制动最长持续时间，单位 ms。
  * @note   反接脉冲期间若实测轮速已降到 SERVO_BRAKE_DONE_MM_S 以下会提前结束，
  *         所以该值只是安全上限。觉得车仍会往回缩/倒车，调小到 50~60；
  *         高速停车仍刹不住可加到 100~120（注意电池瞬时电流和 L298N 温升）。
  */
#define SERVO_BRAKE_REVERSE_MS      80

/**
  * @brief  短时反接制动最短持续时间，单位 ms。
  * @note   防止编码器测速噪声导致脉冲刚发出就被提前结束；一般取 20ms 即可，
  *         应小于等于 SERVO_BRAKE_REVERSE_MS。
  */
#define SERVO_BRAKE_REVERSE_MIN_MS  20

/**
  * @brief  反接制动驱动强度，单位 % 占空比（范围 0~100）。
  * @note   100 为全压反向驱动，制动最强；若电池电压被拉低导致 STM32 复位或
  *         L298N 明显发热，可降到 70~80（制动稍弱但电流冲击更小）。
  */
#define SERVO_BRAKE_REVERSE_PERCENT 100

/**
  * @brief  停车时是否启动反接制动的实测轮速阈值，单位 mm/s。
  * @note   Servo_Stop() 时某轮实测轮速绝对值大于该值才发反接脉冲；
  *         小于等于该值认为已基本静止，直接进入高边短接保持，避免原地抖动/倒车。
  */
#define SERVO_BRAKE_TRIGGER_MM_S    60.0f

/**
  * @brief  反接制动结束判据：轮速沿原运动方向降到该值以下（或已反向）即结束脉冲，单位 mm/s。
  * @note   调大则更早结束反接、可能残留少量前滑；调小则反接更久、停得更死但可能过冲反向。
  */
#define SERVO_BRAKE_DONE_MM_S       60.0f

/**
  * @brief  初始化电机驱动：PA0/PA1 为 TIM2 PWM 输出，PB12~PB15 为方向输出。
  * @param  无
  * @return 无
  * @note   上电后两轮默认停止（PWM=0，IN1~IN4 全部低电平），制动状态机为空闲。
  */
void Servo_Init(void);

/**
  * @brief  同时设置左右两轮的目标转速百分比（线性映射到 PWM 占空比）。
  * @param  LeftSpeedPercent   左轮转速，范围 -100 ~ +100：
  *                            正数正转、负数反转、0 停止；+100 对应 100% 占空比。
  * @param  RightSpeedPercent  右轮转速，范围 -100 ~ +100，含义同上。
  * @return 无
  * @note   duty = SERVO_START_DUTY_PERCENT + |speed| * (100 - SERVO_START_DUTY_PERCENT) / 100
  *         （speed 非 0 时），即去除电机死区后占空比与参数成线性关系；speed=0 时占空比为 0。
  *         越界参数会被自动限幅到 -100 ~ +100。主循环可以直接调用本函数
  *         修改轮速，不需要关心定时器寄存器。
  *         调用本函数会复位两轮制动状态机（结束反接脉冲/高边短接保持）。
  */
void Servo_SetWheelSpeed(int16_t LeftSpeedPercent, int16_t RightSpeedPercent);

/**
  * @brief  单独设置左轮转速百分比，右轮保持不变。
  * @param  LeftSpeedPercent 左轮转速，范围 -100 ~ +100。
  * @return 无
  */
void Servo_SetLeftSpeed(int16_t LeftSpeedPercent);

/**
  * @brief  单独设置右轮转速百分比，左轮保持不变。
  * @param  RightSpeedPercent 右轮转速，范围 -100 ~ +100。
  * @return 无
  */
void Servo_SetRightSpeed(int16_t RightSpeedPercent);

/**
  * @brief  停车制动入口：按两轮最近一次实测轮速，逐轮自动执行
  *         “短时反接制动 -> 高边短接制动保持”；实测已静止的轮子直接进入高边短接保持。
  * @param  无
  * @return 无
  * @note   1) 可重复调用（如运动控制每 10ms 调用一次）：处于反接/保持过程中不会重启脉冲。
  *         2) 反接脉冲的推进和自动切换由 Servo_BrakeTask() 完成，主循环必须每 10ms 调用它。
  *         3) 需要“松油门自然滑行/用手推车”时改用 Servo_Coast()。
  */
void Servo_Stop(void);

/**
  * @brief  两轮自由滑行：IN1~IN4 全部拉低、PWM=0，电机与电桥断开（coast）。
  * @param  无
  * @return 无
  * @note   仅用于上电初始化/需要手推车的场景；同时复位制动状态机。
  */
void Servo_Coast(void);

/**
  * @brief  两轮直接进入高边短接制动保持（跳过反接脉冲）：IN1~IN4 全高、ENA/ENB 100% 占空比。
  * @param  无
  * @return 无
  * @note   用于需要立即锁住车轮、不要反向脉冲的场景；正常“S”停车请用 Servo_Stop()。
  */
void Servo_Brake(void);

/**
  * @brief  停车制动状态机周期任务：推进“短时反接制动 -> 高边短接制动保持”。
  * @param  LeftSpeed_mm_s   左轮当前实测线速度，单位 mm/s，正为前进方向、负为后退方向
  *                          （直接传 Encoder_GetSpeedLeft_mm_s() 的返回值）。
  * @param  RightSpeed_mm_s  右轮当前实测线速度，单位 mm/s，正为前进方向、负为后退方向
  *                          （直接传 Encoder_GetSpeedRight_mm_s() 的返回值）。
  * @return 无
  * @note   1) 必须放在主循环 10ms 控制周期内、Encoder_Update() 与 Motion_ControlStep()
  *            之后调用；本函数只缓存速度并推进已经在进行的反接/保持，不会主动启动制动。
  *         2) 反接脉冲中：距触发已超过 SERVO_BRAKE_REVERSE_MIN_MS 且实测轮速沿原方向
  *            不大于 SERVO_BRAKE_DONE_MM_S 时，立即切为高边短接保持；
  *            超过 SERVO_BRAKE_REVERSE_MS 则无论轮速如何都切为高边短接保持。
  */
void Servo_BrakeTask(float LeftSpeed_mm_s, float RightSpeed_mm_s);

/**
  * @brief  读取最近一次设置的左轮目标转速百分比。
  * @param  无
  * @return 左轮目标转速，范围 -100 ~ +100。
  */
int16_t Servo_GetTargetLeft(void);

/**
  * @brief  读取最近一次设置的右轮目标转速百分比。
  * @param  无
  * @return 右轮目标转速，范围 -100 ~ +100。
  */
int16_t Servo_GetTargetRight(void);

#endif
