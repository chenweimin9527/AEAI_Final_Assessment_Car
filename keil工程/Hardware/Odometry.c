#include <math.h>
#include "Odometry.h"
#include "Encoder.h"
#include "JY61P.h"

#define ODOMETRY_PI                 3.14159265f
/* 如果发现车头左偏时 Y 坐标反而变小（航向符号相反），把此宏改为 -1.0f */
#define ODOMETRY_YAW_SIGN           (+1.0f)

static float   s_X_mm = 0.0f;
static float   s_Y_mm = 0.0f;
static float   s_Yaw_deg = 0.0f;
static float   s_YawOffset_deg = 0.0f;
static uint8_t s_FirstValid = 1;

static float Odometry_Wrap180(float Angle)
{
    while (Angle > 180.0f)
    {
        Angle -= 360.0f;
    }
    while (Angle < -180.0f)
    {
        Angle += 360.0f;
    }
    return Angle;
}

void Odometry_Init(void)
{
    s_X_mm = 0.0f;
    s_Y_mm = 0.0f;
    s_Yaw_deg = 0.0f;
    s_YawOffset_deg = 0.0f;
    s_FirstValid = 1;
}

void Odometry_Reset(void)
{
    Odometry_Init();
}

void Odometry_Update(void)
{
    float YawRaw;
    float DeltaLeft;
    float DeltaRight;
    float DeltaCenter;
    float YawRad;

    if (!JY61P_IsOnline())
    {
        return;
    }

    YawRaw = JY61P_GetYaw() * ODOMETRY_YAW_SIGN;
    if (s_FirstValid)
    {
        s_YawOffset_deg = YawRaw;
        s_FirstValid = 0;
    }
    s_Yaw_deg = Odometry_Wrap180(YawRaw - s_YawOffset_deg);

    DeltaLeft = Encoder_GetDeltaLeft_mm();
    DeltaRight = Encoder_GetDeltaRight_mm();
    DeltaCenter = (DeltaLeft + DeltaRight) * 0.5f;

    YawRad = s_Yaw_deg * ODOMETRY_PI / 180.0f;
    s_X_mm += DeltaCenter * cosf(YawRad);
    s_Y_mm += DeltaCenter * sinf(YawRad);
}

float Odometry_GetX_mm(void)
{
    return s_X_mm;
}

float Odometry_GetY_mm(void)
{
    return s_Y_mm;
}

float Odometry_GetYaw_deg(void)
{
    return s_Yaw_deg;
}
