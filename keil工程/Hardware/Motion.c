#include <math.h>
#include "Motion.h"
#include "Servo.h"
#include "Odometry.h"
#include "Encoder.h"

#define MOTION_PI                   3.14159265f

static Motion_Mode_t s_Mode = MOTION_MODE_STOP;
static int16_t s_SpeedPercent = MOTION_DEFAULT_SPEED_PERCENT;
static float s_TargetYawDeg = 0.0f;

/* 航向 PID 状态（P + I + D，带积分分离、D 用轮速差运动学角速度、输出变化率限制） */
static float s_YawIntegral = 0.0f;
static float s_YawRateFiltered = 0.0f;
static float s_LastCorrection = 0.0f;
static uint8_t s_HeadingInit = 1;

/* 导航状态 */
static float s_GotoTargetX_mm = 0.0f;
static float s_GotoTargetY_mm = 0.0f;
static uint8_t s_GotoPhase = 0;   /* 0=原地对准，1=直线驶向目标，2=短接制动 */
static uint8_t s_GotoHeadingLocked = 0;
static float s_GotoLockedYawDeg = 0.0f;
static uint8_t s_GotoSettleTicks = 0;  /* 停车阶段连续停稳的 10ms 周期计数 */
static uint8_t s_GotoRetryCount = 0;   /* 停稳后仍在到达圈外、重新靠近的次数 */

static float Motion_Wrap180(float Angle)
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

static char Motion_ToUpper(char ch)
{
    if ((ch >= 'a') && (ch <= 'z'))
    {
        return (char)(ch - 'a' + 'A');
    }
    return ch;
}

/* 复位航向控制器：切换模式、重新对准、进入新航段时调用，避免旧积分/微分支残留 */
static void Motion_ResetHeadingController(void)
{
    s_YawIntegral = 0.0f;
    s_YawRateFiltered = 0.0f;
    s_LastCorrection = 0.0f;
    s_HeadingInit = 1;
}

/**
  * @brief  计算航向差速纠偏量（百分比，左轮减、右轮加）。
  * @param  ErrorDeg      航向误差，度，正表示目标在逆时针方向
  * @param  DeltaTimeSec  控制周期，s
  * @param  MaxCorrection 本次允许的最大纠偏绝对值，百分比（由基础速度决定，防内侧轮反转）
  * @return 纠偏百分比（带符号、已四舍五入，范围 -MaxCorrection ~ +MaxCorrection）
  */
static int16_t Motion_CalculateCorrection(float ErrorDeg, float DeltaTimeSec, int16_t MaxCorrection)
{
    float Corr;
    float RawRate;
    float RateAlpha;
    float Step;

    if (MaxCorrection < 0)
    {
        MaxCorrection = 0;
    }

    if (s_HeadingInit)
    {
        s_YawRateFiltered = 0.0f;
        s_HeadingInit = 0;
    }

    /* 阻尼项：用左右轮速差算车体实际角速度（度/s，逆时针为正）。
     * 编码器 10ms 采样、无 IMU 回传延迟，比直接对 10Hz 航向值求差分平滑得多；
     * 右轮快于左轮(vR-vL>0) -> 车体逆时针转 -> 角速度为正 -> 纠偏量为负(打右舵)，
     * 即天然与转向反向，起到阻尼作用，抑制左右摇摆。 */
    RawRate = ((Encoder_GetSpeedRight_mm_s() - Encoder_GetSpeedLeft_mm_s()) /
               MOTION_TRACK_WIDTH_MM) * (180.0f / MOTION_PI);
    RateAlpha = DeltaTimeSec / (MOTION_HEADING_D_FILTER_S + DeltaTimeSec);
    s_YawRateFiltered += RateAlpha * (RawRate - s_YawRateFiltered);

    /* 积分分离：只有小偏差时积分，大偏差时缓慢衰减，防止积分饱和导致过冲 */
    if (fabsf(ErrorDeg) < MOTION_HEADING_I_ZONE_DEG)
    {
        s_YawIntegral += ErrorDeg * DeltaTimeSec;
        if (s_YawIntegral > MOTION_HEADING_I_LIMIT)
        {
            s_YawIntegral = MOTION_HEADING_I_LIMIT;
        }
        else if (s_YawIntegral < -MOTION_HEADING_I_LIMIT)
        {
            s_YawIntegral = -MOTION_HEADING_I_LIMIT;
        }
    }
    else
    {
        s_YawIntegral *= 0.98f;
    }

    Corr = (MOTION_HEADING_KP * ErrorDeg) + (MOTION_HEADING_KI * s_YawIntegral);
    Corr *= MOTION_STEER_SIGN;
    /* 阻尼项不乘 STEER_SIGN：它直接抵消车体真实转向速度，与航向读数正负号约定无关 */
    Corr -= MOTION_HEADING_KD * s_YawRateFiltered;

    if (Corr > (float)MaxCorrection)
    {
        Corr = (float)MaxCorrection;
    }
    else if (Corr < -(float)MaxCorrection)
    {
        Corr = -(float)MaxCorrection;
    }

    /* 输出变化率限制：让打舵有一个平滑斜坡，避免轮子一左一右猛甩造成车头摇摆 */
    Step = MOTION_STEER_SLEW_PERCENT_PER_S * DeltaTimeSec;
    if (Corr > (s_LastCorrection + Step))
    {
        Corr = s_LastCorrection + Step;
    }
    else if (Corr < (s_LastCorrection - Step))
    {
        Corr = s_LastCorrection - Step;
    }
    s_LastCorrection = Corr;

    if (Corr >= 0.0f)
    {
        return (int16_t)(Corr + 0.5f);
    }
    return (int16_t)(Corr - 0.5f);
}

/* 按当前速度设定 V 的值缩放导航基准百分比：V=50（默认）时保持原导航速度不变，
 * V 越大导航越快、越小越慢；四舍五入且非零设定至少输出 1%，避免进入死区停住 */
static int16_t Motion_ScaleGotoSpeed(int16_t BasePercentAtDefault)
{
    int32_t Scaled;

    if (s_SpeedPercent <= 0)
    {
        return 0;
    }
    Scaled = ((int32_t)s_SpeedPercent * (int32_t)BasePercentAtDefault +
              (MOTION_DEFAULT_SPEED_PERCENT / 2)) / MOTION_DEFAULT_SPEED_PERCENT;
    if (Scaled < 1)
    {
        Scaled = 1;
    }
    else if (Scaled > 100)
    {
        Scaled = 100;
    }
    return (int16_t)Scaled;
}

/* 按基础速度计算允许的最大纠偏百分比，保证内侧轮不反转（不原地打转） */
static int16_t Motion_GetMaxCorrection(float BaseSpeedPercent)
{
    float Limit = fabsf(BaseSpeedPercent) * MOTION_STEER_CORRECTION_RATIO;

    if (Limit > (float)MOTION_MAX_STEER_CORRECTION)
    {
        Limit = (float)MOTION_MAX_STEER_CORRECTION;
    }
    if (Limit < 0.0f)
    {
        Limit = 0.0f;
    }
    return (int16_t)Limit;
}

/* 从字符串中解析一个十进制整数；允许前面有 , 空格 : 等分隔符 */
static uint8_t Motion_ParseInt(const char **Pointer, int32_t *Value)
{
    const char *p = *Pointer;
    int32_t v = 0;
    uint8_t Sign = 0;
    uint8_t Digits = 0;

    while ((*p == ' ') || (*p == '\t') || (*p == ',') || (*p == ':') || (*p == '='))
    {
        p++;
    }

    if (*p == '+')
    {
        p++;
    }
    else if (*p == '-')
    {
        Sign = 1;
        p++;
    }

    while ((*p >= '0') && (*p <= '9'))
    {
        v = v * 10 + (int32_t)(*p - '0');
        p++;
        Digits = 1;
    }

    if (!Digits)
    {
        return 0;
    }

    if (Sign)
    {
        v = -v;
    }
    *Value = v;
    *Pointer = p;
    return 1;
}

void Motion_Init(void)
{
    s_Mode = MOTION_MODE_STOP;
    s_SpeedPercent = MOTION_DEFAULT_SPEED_PERCENT;
    s_TargetYawDeg = 0.0f;
    s_GotoTargetX_mm = 0.0f;
    s_GotoTargetY_mm = 0.0f;
    s_GotoPhase = 0;
    s_GotoHeadingLocked = 0;
    s_GotoLockedYawDeg = 0.0f;
    s_GotoSettleTicks = 0;
    s_GotoRetryCount = 0;
    Motion_ResetHeadingController();
    Servo_Coast();   /* 上电时松开电机，便于摆车/手推；任何 S/GOTO 停车后则保持短接制动 */
}

void Motion_ExecuteCommand(const char *CommandLine)
{
    const char *p = CommandLine;
    char Cmd;
    int32_t Value1;
    int32_t Value2;

    if (p == 0)
    {
        return;
    }

    while ((*p == ' ') || (*p == '\t'))
    {
        p++;
    }
    if (*p == '$')
    {
        p++;
    }
    if (*p == '\0')
    {
        return;
    }

    Cmd = Motion_ToUpper(*p);
    p++;

    switch (Cmd)
    {
        case 'F':
            if (s_Mode != MOTION_MODE_FORWARD)
            {
                s_TargetYawDeg = Odometry_GetYaw_deg();
                Motion_ResetHeadingController();
            }
            s_Mode = MOTION_MODE_FORWARD;
            break;

        case 'B':
            if (s_Mode != MOTION_MODE_BACKWARD)
            {
                s_TargetYawDeg = Odometry_GetYaw_deg();
                Motion_ResetHeadingController();
            }
            s_Mode = MOTION_MODE_BACKWARD;
            break;

        case 'L':
            Motion_ResetHeadingController();
            s_Mode = MOTION_MODE_TURN_LEFT;
            break;

        case 'R':
            Motion_ResetHeadingController();
            s_Mode = MOTION_MODE_TURN_RIGHT;
            break;

        case 'S':
            s_Mode = MOTION_MODE_STOP;
            Motion_ResetHeadingController();
            Servo_Stop();
            break;

        case 'V':
            if (Motion_ParseInt(&p, &Value1))
            {
                if (Value1 < 0)
                {
                    Value1 = 0;
                }
                if (Value1 > 100)
                {
                    Value1 = 100;
                }
                s_SpeedPercent = (int16_t)Value1;
            }
            break;

        case 'G':
            if (Motion_ParseInt(&p, &Value1) && Motion_ParseInt(&p, &Value2))
            {
                /* 上位机/串口以 cm 为单位下发目标点，内部换算为 mm */
                s_GotoTargetX_mm = (float)Value1 * 10.0f;
                s_GotoTargetY_mm = (float)Value2 * 10.0f;
                s_GotoPhase = 0;
                s_GotoHeadingLocked = 0;
                s_GotoLockedYawDeg = 0.0f;
                s_GotoSettleTicks = 0;
                s_GotoRetryCount = 0;
                Motion_ResetHeadingController();
                s_Mode = MOTION_MODE_GOTO;
            }
            break;

        default:
            /* 未识别指令忽略 */
            break;
    }
}

void Motion_ControlStep(uint16_t DeltaTimeMs)
{
    float Dt = (float)DeltaTimeMs / 1000.0f;
    float Yaw = Odometry_GetYaw_deg();

    if (Dt <= 0.0f)
    {
        Dt = 0.01f;
    }

    switch (s_Mode)
    {
        case MOTION_MODE_FORWARD:
        case MOTION_MODE_BACKWARD:
        {
            float Error;
            int16_t Base;
            int16_t MaxCorr;
            int16_t Corr;
            int16_t Trim;

            if (s_SpeedPercent == 0)
            {
                Servo_Stop();
                break;
            }

            Error = Motion_Wrap180(s_TargetYawDeg - Yaw);
            Base = (s_Mode == MOTION_MODE_FORWARD) ? s_SpeedPercent : (int16_t)(-s_SpeedPercent);
            MaxCorr = Motion_GetMaxCorrection((float)Base);
            Corr = Motion_CalculateCorrection(Error, Dt, MaxCorr);
            /* 直行配平：正 Trim 让左轮多、右轮少（向右打舵），抵消“总往左偏”的左右轮固有差异 */
            Trim = (int16_t)MOTION_STRAIGHT_TRIM_PERCENT;
            Servo_SetWheelSpeed((int16_t)(Base - Corr + Trim), (int16_t)(Base + Corr - Trim));
            break;
        }

        case MOTION_MODE_TURN_LEFT:
            Servo_SetWheelSpeed((int16_t)(-s_SpeedPercent), s_SpeedPercent);
            break;

        case MOTION_MODE_TURN_RIGHT:
            Servo_SetWheelSpeed(s_SpeedPercent, (int16_t)(-s_SpeedPercent));
            break;

        case MOTION_MODE_GOTO:
        {
            float Dx;
            float Dy;
            float Dist;
            float DesiredYaw;
            float HoldYaw;
            float Error;
            float SpeedAbs;
            float BrakeDist;
            float Base;
            float Trim;
            int16_t MaxCorr;
            int16_t Corr;

            Dx = s_GotoTargetX_mm - Odometry_GetX_mm();
            Dy = s_GotoTargetY_mm - Odometry_GetY_mm();
            Dist = sqrtf(Dx * Dx + Dy * Dy);

            /* 用两轮中较快的那个判断是否停稳，避免平均速度掩盖单轮转动 */
            {
                float SpeedLeft = fabsf(Encoder_GetSpeedLeft_mm_s());
                float SpeedRight = fabsf(Encoder_GetSpeedRight_mm_s());
                SpeedAbs = (SpeedLeft > SpeedRight) ? SpeedLeft : SpeedRight;
            }

            /* V0：与手动模式一致，立即制动保持；重新给 V 后从当前导航阶段继续 */
            if (s_SpeedPercent == 0)
            {
                Servo_Stop();
                break;
            }

            /* 第 2 阶段：停车制动（首次调用触发短时反接制动，随后自动切高边短接保持） */
            if (s_GotoPhase == 2)
            {
                /* 重复调用不会重启反接脉冲：反接状态由 Servo_BrakeTask 按实测轮速/计时推进 */
                Servo_Stop();
                if (SpeedAbs >= MOTION_GOTO_STOP_SPEED_MM_S)
                {
                    s_GotoSettleTicks = 0;
                    break;   /* 仍在滑行，等待停稳后再判是否到达 */
                }
                /* 连续多个周期都停稳才算“停稳”：防反接制动速度过零瞬间被误判为已停 */
                if (s_GotoSettleTicks < 255U)
                {
                    s_GotoSettleTicks++;
                }
                if (s_GotoSettleTicks < MOTION_GOTO_SETTLE_TICKS)
                {
                    break;
                }
                /* 判定到达用“到达判定半径”（较大）：反接制动/滑行后只要仍在较大范围内就算到达，
                 * 避免停在停止半径边缘外一点就被判失败、重新起步后又落到边界外，来回反复 */
                if (Dist <= MOTION_GOTO_ARRIVE_RADIUS_MM)
                {
                    s_Mode = MOTION_MODE_STOP;
                    Motion_ResetHeadingController();
                }
                else if (s_GotoRetryCount >= MOTION_GOTO_MAX_RETRY)
                {
                    /* 兜底：已多次停稳仍未进入到达圈，直接停住，宁可略偏也不再反复挪动 */
                    s_Mode = MOTION_MODE_STOP;
                    Motion_ResetHeadingController();
                }
                else
                {
                    /* 停稳后仍在到达范围外：重新对准并继续靠近；因下次触发停车要进入更小的
                     * 停止移动判定半径，重新起步后不会在到达边界处立刻再次触发制动 */
                    s_GotoRetryCount++;
                    s_GotoPhase = 0;
                    s_GotoHeadingLocked = 0;
                    s_GotoSettleTicks = 0;
                    Motion_ResetHeadingController();
                }
                break;
            }

            /* 停止移动判定：进入较小的停止移动判定半径立即制动 */
            if (Dist <= MOTION_GOTO_STOP_RADIUS_MM)
            {
                s_GotoPhase = 2;
                s_GotoSettleTicks = 0;
                Servo_Stop();
                break;
            }

            DesiredYaw = atan2f(Dy, Dx) * 180.0f / MOTION_PI;
            Error = Motion_Wrap180(DesiredYaw - Yaw);

            /* 第 0 阶段：原地对准目标方向（带滞环：>ENTER 才转，<=DONE 才放行） */
            if (s_GotoPhase == 0)
            {
                if (fabsf(Error) <= MOTION_GOTO_ALIGN_DONE_DEG)
                {
                    s_GotoPhase = 1;
                    Motion_ResetHeadingController();
                }
                else
                {
                    float TurnAbs = (float)MOTION_GOTO_ALIGN_TURN_MIN +
                                    fabsf(Error) * ((float)(MOTION_GOTO_ALIGN_TURN_MAX - MOTION_GOTO_ALIGN_TURN_MIN) / 180.0f);
                    int16_t Turn;

                    if (TurnAbs > (float)MOTION_GOTO_ALIGN_TURN_MAX)
                    {
                        TurnAbs = (float)MOTION_GOTO_ALIGN_TURN_MAX;
                    }
                    Turn = (int16_t)(TurnAbs + 0.5f);
                    if (Error > 0.0f)
                    {
                        Servo_SetWheelSpeed((int16_t)(-Turn), Turn);   /* 逆时针转，减小正误差 */
                    }
                    else
                    {
                        Servo_SetWheelSpeed(Turn, (int16_t)(-Turn));
                    }
                    break;
                }
            }

            /* 第 1 阶段：直线接近 */
            if ((!s_GotoHeadingLocked) && (Dist <= MOTION_GOTO_HEADING_LOCK_MM))
            {
                /* 最后一段锁定方位角：避免近距离时 atan2 对横向几厘米误差过于敏感而原地打转 */
                s_GotoHeadingLocked = 1;
                s_GotoLockedYawDeg = DesiredYaw;
                Motion_ResetHeadingController();
            }

            HoldYaw = s_GotoHeadingLocked ? s_GotoLockedYawDeg : DesiredYaw;
            Error = Motion_Wrap180(HoldYaw - Yaw);

            /* 按当前实际速度提前制动：预测停车点进入“停止移动判定半径”才制动，
             * 即 当前距目标 - 轮速×预留时间 ≤ 停止半径。
             * 反接制动停得比自然滑行快得多，预留时间已改成小值；同时把动态触发距离
             * 封顶在“到达判定半径 - 10mm”，保证触发停车时离目标更近，不会刹在到达圈外反复重试 */
            BrakeDist = SpeedAbs * MOTION_GOTO_BRAKE_LEAD_S + MOTION_GOTO_STOP_RADIUS_MM;
            if (BrakeDist > MOTION_GOTO_BRAKE_TRIGGER_MAX_MM)
            {
                BrakeDist = MOTION_GOTO_BRAKE_TRIGGER_MAX_MM;
            }
            if (BrakeDist < MOTION_GOTO_STOP_RADIUS_MM)
            {
                BrakeDist = MOTION_GOTO_STOP_RADIUS_MM;
            }
            if ((SpeedAbs > MOTION_GOTO_STOP_SPEED_MM_S) && (Dist <= BrakeDist))
            {
                s_GotoPhase = 2;
                s_GotoSettleTicks = 0;
                Servo_Stop();
                break;
            }

            /* 导航速度跟随当前 V 设定按比例缩放：距离较远用巡航基准，进入慢速区用慢速基准 */
            Base = (float)Motion_ScaleGotoSpeed((Dist < MOTION_GOTO_SLOW_DISTANCE_MM) ?
                                                MOTION_GOTO_SLOW_SPEED_PERCENT :
                                                MOTION_GOTO_SPEED_PERCENT);
            MaxCorr = Motion_GetMaxCorrection(Base);
            Corr = Motion_CalculateCorrection(Error, Dt, MaxCorr);
            Trim = MOTION_STRAIGHT_TRIM_PERCENT;
            Servo_SetWheelSpeed((int16_t)(Base - Corr + Trim), (int16_t)(Base + Corr - Trim));
            break;
        }

        case MOTION_MODE_STOP:
        default:
            break;
    }
}

uint8_t Motion_GetMode(void)
{
    return (uint8_t)s_Mode;
}

const char *Motion_GetCommandName(void)
{
    switch (s_Mode)
    {
        case MOTION_MODE_FORWARD:
            return "前进";
        case MOTION_MODE_BACKWARD:
            return "后退";
        case MOTION_MODE_TURN_LEFT:
            return "左转";
        case MOTION_MODE_TURN_RIGHT:
            return "右转";
        case MOTION_MODE_GOTO:
            return "导航";
        case MOTION_MODE_STOP:
        default:
            return "停止";
    }
}

int16_t Motion_GetSpeedPercent(void)
{
    return s_SpeedPercent;
}
