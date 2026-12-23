#include "stm32f10x.h"
#include "Timer.h"
#include "OLED.h"
#include "Servo.h"
#include "Encoder.h"
#include "Serial.h"
#include "JY61P.h"
#include "Odometry.h"
#include "Motion.h"
#include "Telemetry.h"

/**
  * ============================ 硬件引脚对照 ============================
  * 电机驱动 L298N（方案 B：5V 端子悬空，ENA/ENB 跳线帽拔掉）：
  *   ENA -> PA0（TIM2_CH1 PWM，左轮）      ENB -> PA1（TIM2_CH2 PWM，右轮）
  *   IN1 -> PB12   IN2 -> PB13（左电机）   IN3 -> PB14   IN4 -> PB15（右电机）
  * 编码器（VCC 接 3.3V 轨）：
  *   左 A/B -> PA6/PA7（TIM3 编码器模式）  右 A/B -> PB6/PB7（TIM4 编码器模式）
  * JY61P（3.3V 供电）：
  *   JY61P_TX -> PA10（USART1_RX）         JY61P_RX -> PA9（USART1_TX）
  * HC-05（VCC 接 5V 轨）：
  *   HC-05_TXD -> PA3（USART2_RX）         HC-05_RXD -> PA2（USART2_TX）
  * OLED（I2C 软件驱动，3.3V 供电）：
  *   SCL -> PB10   SDA -> PB11
  *
  * ============================ 串口指令（9600 8N1） ============================
  *   F 前进    B 后退    L 原地左转    R 原地右转    S 停止
  *   V50 设置速度 50%（0~100，也支持 V,50 / V 50）
  *   G,100,50 导航到坐标 X=100cm、Y=50cm 处（也支持 G 100 50，供地面站点哪走哪）
  * 每条指令以回车/换行结尾，Serial Bluetooth Terminal 默认发送即可。
  * 电机转速可直接调用 Servo_SetWheelSpeed(左%, 右%) 线性修改（-100~+100）。
  */

int main(void)
{
    char CommandLine[48];
    uint32_t Now;
    uint32_t LastControl;
    uint32_t LastDisplay;
    uint16_t DeltaMs;

    /* 中断优先级分组：2 位抢占优先级 + 2 位响应优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    /* 外设初始化顺序：时基 -> 显示 -> 电机 -> 编码器 -> 通信 -> 姿态 -> 里程计 -> 控制 */
    Timer_Init();
    OLED_Init();
    Servo_Init();
    Encoder_Init();
    Serial_Init();
    JY61P_Init();
    Odometry_Init();
    Motion_Init();
    Telemetry_Init();

    /* 开机先显示初始状态 */
    OLED_ShowCarStatus(Motion_GetCommandName(),
                       Motion_GetSpeedPercent(),
                       Servo_GetTargetLeft(),
                       Servo_GetTargetRight(),
                       Odometry_GetYaw_deg(),
                       Odometry_GetX_mm(),
                       Odometry_GetY_mm());

    LastControl = Timer_GetTick_ms();
    LastDisplay = LastControl;

    while (1)
    {
        Now = Timer_GetTick_ms();

        /* 10ms 控制周期：编码器采样 -> 里程计更新 -> 运动控制 */
        if ((uint32_t)(Now - LastControl) >= 10U)
        {
            DeltaMs = (uint16_t)(Now - LastControl);
            LastControl = Now;
            if (DeltaMs > 100U)
            {
                DeltaMs = 100U;
            }

            Encoder_Update(DeltaMs);
            Odometry_Update();
            Motion_ControlStep(DeltaMs);
            /* 推进停车制动状态机：短时反接制动 -> 高边短接保持（传入最新编码器实测轮速） */
            Servo_BrakeTask(Encoder_GetSpeedLeft_mm_s(), Encoder_GetSpeedRight_mm_s());
        }

        /* 串口指令：非阻塞按行读取并执行 */
        if (Serial_ReadLine(CommandLine, (uint16_t)sizeof(CommandLine)) > 0U)
        {
            Motion_ExecuteCommand(CommandLine);
        }

        /* 100ms 显示与遥测周期：OLED 刷新 + 向 HC-05 发送状态帧 */
        if ((uint32_t)(Now - LastDisplay) >= 100U)
        {
            LastDisplay = Now;

            OLED_ShowCarStatus(Motion_GetCommandName(),
                               Motion_GetSpeedPercent(),
                               Servo_GetTargetLeft(),
                               Servo_GetTargetRight(),
                               Odometry_GetYaw_deg(),
                               Odometry_GetX_mm(),
                               Odometry_GetY_mm());

            Telemetry_Send();
        }
    }
}
