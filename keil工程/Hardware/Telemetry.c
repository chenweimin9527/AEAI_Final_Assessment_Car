#include <stdio.h>
#include "Telemetry.h"
#include "Serial.h"
#include "Timer.h"
#include "Odometry.h"
#include "Encoder.h"
#include "Motion.h"
#include "JY61P.h"

void Telemetry_Init(void)
{
    /* 预留：后续若增加电池电压等遥测项，可在此初始化 ADC */
}

void Telemetry_Send(void)
{
    char Buffer[128];
    int32_t X_mm;
    int32_t Y_mm;
    int32_t Yaw_cdeg;
    int32_t VelLeft;
    int32_t VelRight;
    int32_t Roll_cdeg;
    int32_t Pitch_cdeg;

    X_mm = (int32_t)Odometry_GetX_mm();
    Y_mm = (int32_t)Odometry_GetY_mm();
    Yaw_cdeg = (int32_t)(Odometry_GetYaw_deg() * 100.0f);
    VelLeft = (int32_t)Encoder_GetSpeedLeft_mm_s();
    VelRight = (int32_t)Encoder_GetSpeedRight_mm_s();
    Roll_cdeg = (int32_t)(JY61P_GetRoll() * 100.0f);
    Pitch_cdeg = (int32_t)(JY61P_GetPitch() * 100.0f);

    /* 前 8 个字段与原协议一致，末尾追加 roll/pitch（×100，度），旧地面站可忽略 */
    sprintf(Buffer,
            "$T,%lu,%ld,%ld,%ld,%ld,%ld,%d,%ld,%ld\n",
            (unsigned long)Timer_GetTick_ms(),
            (long)X_mm,
            (long)Y_mm,
            (long)Yaw_cdeg,
            (long)VelLeft,
            (long)VelRight,
            (int)Motion_GetMode(),
            (long)Roll_cdeg,
            (long)Pitch_cdeg);

    Serial_SendString(Buffer);
}
