#include "stm32f10x.h"
#include "Timer.h"
#include "Servo.h"

#define SERVO_TIMER             TIM2
#define SERVO_PWM_PERIOD        (100 - 1)       /* ARR=99，配合 PSC=35 得 20kHz */
#define SERVO_PWM_PSC           (36 - 1)
#define SERVO_PWM_FULL          (SERVO_PWM_PERIOD + 1)  /* CCR=100 > ARR，输出恒高（100% 占空比） */

/* 单轮停车制动状态 */
typedef enum
{
    SERVO_BRAKE_IDLE = 0,       /* 未制动：驱动中或滑行自由状态 */
    SERVO_BRAKE_REVERSE,        /* 短时反接制动脉冲进行中 */
    SERVO_BRAKE_HOLD            /* 高边短接制动保持 */
} Servo_BrakeState_t;

static int16_t s_LeftTarget = 0;
static int16_t s_RightTarget = 0;

/* 制动状态机（左右轮独立） */
static Servo_BrakeState_t s_LeftBrakeState = SERVO_BRAKE_IDLE;
static Servo_BrakeState_t s_RightBrakeState = SERVO_BRAKE_IDLE;
static uint32_t s_LeftBrakeStartMs = 0;
static uint32_t s_RightBrakeStartMs = 0;
static int8_t   s_LeftMotionSign = 0;   /* 触发反接时的实测滚动方向：+1 前进方向、-1 后退方向 */
static int8_t   s_RightMotionSign = 0;
static float    s_LeftSpeed_mm_s = 0.0f;  /* 最近一次实测轮速（供 Servo_Stop 判断是否反接） */
static float    s_RightSpeed_mm_s = 0.0f;

static int16_t Servo_ClampPercent(int16_t Speed)
{
    if (Speed > 100)
    {
        Speed = 100;
    }
    else if (Speed < -100)
    {
        Speed = -100;
    }
    return Speed;
}

static float Servo_AbsFloat(float Value)
{
    return (Value < 0.0f) ? -Value : Value;
}

static uint16_t Servo_PercentToCompare(int16_t Speed)
{
    uint16_t AbsSpeed;

    if (Speed == 0)
    {
        return 0U;
    }

    if (Speed < 0)
    {
        AbsSpeed = (uint16_t)(-Speed);
    }
    else
    {
        AbsSpeed = (uint16_t)Speed;
    }

    /* 死区补偿：非零速度 -> SERVO_START_DUTY_PERCENT ~ 100，避免低速占空比起动不了 */
    return (uint16_t)(SERVO_START_DUTY_PERCENT +
                      ((uint32_t)AbsSpeed * (100U - SERVO_START_DUTY_PERCENT)) / 100U);
}

/* 反接制动占空比：直接按 SERVO_BRAKE_REVERSE_PERCENT 线性换算，不做死区补偿 */
static uint16_t Servo_BrakeDutyCompare(void)
{
    uint32_t Percent = (uint32_t)SERVO_BRAKE_REVERSE_PERCENT;

    if (Percent > 100U)
    {
        Percent = 100U;
    }
    return (uint16_t)((Percent * (uint32_t)SERVO_PWM_FULL) / 100U);
}

static void Servo_SetLeftDirection(int16_t Speed)
{
    if (Speed > 0)
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_12);
        GPIO_ResetBits(GPIOB, GPIO_Pin_13);
    }
    else if (Speed < 0)
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_12);
        GPIO_SetBits(GPIOB, GPIO_Pin_13);
    }
    else
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13);
    }
}

static void Servo_SetRightDirection(int16_t Speed)
{
    uint8_t Forward;

    if (Speed > 0)
    {
        Forward = 1;
    }
    else if (Speed < 0)
    {
        Forward = 0;
    }
    else
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_14 | GPIO_Pin_15);
        return;
    }

#if SERVO_RIGHT_DIR_INVERT
    Forward = (uint8_t)(!Forward);
#endif

    if (Forward)
    {
        GPIO_SetBits(GPIOB, GPIO_Pin_14);
        GPIO_ResetBits(GPIOB, GPIO_Pin_15);
    }
    else
    {
        GPIO_ResetBits(GPIOB, GPIO_Pin_14);
        GPIO_SetBits(GPIOB, GPIO_Pin_15);
    }
}

/* 高边短接保持：IN 全高（两输出均拉高到 VS）+ PWM 100% 占空比 */
static void Servo_HoldLeft(void)
{
    GPIO_SetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13);
    TIM_SetCompare1(SERVO_TIMER, SERVO_PWM_FULL);
}

static void Servo_HoldRight(void)
{
    GPIO_SetBits(GPIOB, GPIO_Pin_14 | GPIO_Pin_15);
    TIM_SetCompare2(SERVO_TIMER, SERVO_PWM_FULL);
}

/* 左轮启动停车制动：仍在滚动则发短时反接脉冲（方向与滚动方向相反），已静止则直接高边短接保持 */
static void Servo_StartBrakeLeft(float Speed_mm_s)
{
    if (Servo_AbsFloat(Speed_mm_s) > SERVO_BRAKE_TRIGGER_MM_S)
    {
        s_LeftMotionSign = (Speed_mm_s > 0.0f) ? (int8_t)1 : (int8_t)(-1);
        s_LeftBrakeStartMs = Timer_GetTick_ms();
        s_LeftBrakeState = SERVO_BRAKE_REVERSE;
        /* 反接驱动：滚动方向取反后作为方向脚，占空比按反接强度设置 */
        Servo_SetLeftDirection((int16_t)(-s_LeftMotionSign));
        TIM_SetCompare1(SERVO_TIMER, Servo_BrakeDutyCompare());
    }
    else
    {
        s_LeftBrakeState = SERVO_BRAKE_HOLD;
        Servo_HoldLeft();
    }
}

/* 右轮启动停车制动，逻辑同左轮 */
static void Servo_StartBrakeRight(float Speed_mm_s)
{
    if (Servo_AbsFloat(Speed_mm_s) > SERVO_BRAKE_TRIGGER_MM_S)
    {
        s_RightMotionSign = (Speed_mm_s > 0.0f) ? (int8_t)1 : (int8_t)(-1);
        s_RightBrakeStartMs = Timer_GetTick_ms();
        s_RightBrakeState = SERVO_BRAKE_REVERSE;
        Servo_SetRightDirection((int16_t)(-s_RightMotionSign));
        TIM_SetCompare2(SERVO_TIMER, Servo_BrakeDutyCompare());
    }
    else
    {
        s_RightBrakeState = SERVO_BRAKE_HOLD;
        Servo_HoldRight();
    }
}

/**
  * @brief  初始化电机驱动引脚与 TIM2 双路 PWM。
  */
void Servo_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    /* PA0/PA1：TIM2_CH1/CH2 复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PB12~PB15：L298N 方向控制，普通推挽输出 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);

    /* TIM2：72MHz / 36 = 2MHz，2MHz / 100 = 20kHz PWM */
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period = SERVO_PWM_PERIOD;
    TIM_TimeBaseInitStructure.TIM_Prescaler = SERVO_PWM_PSC;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(SERVO_TIMER, &TIM_TimeBaseInitStructure);

    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC1Init(SERVO_TIMER, &TIM_OCInitStructure);
    TIM_OC2Init(SERVO_TIMER, &TIM_OCInitStructure);

    TIM_OC1PreloadConfig(SERVO_TIMER, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(SERVO_TIMER, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(SERVO_TIMER, ENABLE);

    TIM_SetCompare1(SERVO_TIMER, 0);
    TIM_SetCompare2(SERVO_TIMER, 0);
    TIM_Cmd(SERVO_TIMER, ENABLE);

    s_LeftTarget = 0;
    s_RightTarget = 0;
    s_LeftBrakeState = SERVO_BRAKE_IDLE;
    s_RightBrakeState = SERVO_BRAKE_IDLE;
    s_LeftBrakeStartMs = 0;
    s_RightBrakeStartMs = 0;
    s_LeftMotionSign = 0;
    s_RightMotionSign = 0;
    s_LeftSpeed_mm_s = 0.0f;
    s_RightSpeed_mm_s = 0.0f;
}

void Servo_SetWheelSpeed(int16_t LeftSpeedPercent, int16_t RightSpeedPercent)
{
    LeftSpeedPercent = Servo_ClampPercent(LeftSpeedPercent);
    RightSpeedPercent = Servo_ClampPercent(RightSpeedPercent);

    s_LeftTarget = LeftSpeedPercent;
    s_RightTarget = RightSpeedPercent;

    /* 收到新的驱动指令：复位制动状态机，结束反接脉冲或高边短接保持 */
    s_LeftBrakeState = SERVO_BRAKE_IDLE;
    s_RightBrakeState = SERVO_BRAKE_IDLE;

    Servo_SetLeftDirection(LeftSpeedPercent);
    Servo_SetRightDirection(RightSpeedPercent);

    TIM_SetCompare1(SERVO_TIMER, Servo_PercentToCompare(LeftSpeedPercent));
    TIM_SetCompare2(SERVO_TIMER, Servo_PercentToCompare(RightSpeedPercent));
}

void Servo_SetLeftSpeed(int16_t LeftSpeedPercent)
{
    Servo_SetWheelSpeed(LeftSpeedPercent, s_RightTarget);
}

void Servo_SetRightSpeed(int16_t RightSpeedPercent)
{
    Servo_SetWheelSpeed(s_LeftTarget, RightSpeedPercent);
}

void Servo_Coast(void)
{
    s_LeftTarget = 0;
    s_RightTarget = 0;
    s_LeftBrakeState = SERVO_BRAKE_IDLE;
    s_RightBrakeState = SERVO_BRAKE_IDLE;
    GPIO_ResetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);
    TIM_SetCompare1(SERVO_TIMER, 0);
    TIM_SetCompare2(SERVO_TIMER, 0);
}

void Servo_Stop(void)
{
    s_LeftTarget = 0;
    s_RightTarget = 0;

    /* 只有空闲（未进入制动流程）的轮子才启动制动；反接/保持中重复调用不重启脉冲 */
    if (s_LeftBrakeState == SERVO_BRAKE_IDLE)
    {
        Servo_StartBrakeLeft(s_LeftSpeed_mm_s);
    }
    if (s_RightBrakeState == SERVO_BRAKE_IDLE)
    {
        Servo_StartBrakeRight(s_RightSpeed_mm_s);
    }
}

void Servo_Brake(void)
{
    s_LeftTarget = 0;
    s_RightTarget = 0;
    s_LeftBrakeState = SERVO_BRAKE_HOLD;
    s_RightBrakeState = SERVO_BRAKE_HOLD;
    Servo_HoldLeft();
    Servo_HoldRight();
}

void Servo_BrakeTask(float LeftSpeed_mm_s, float RightSpeed_mm_s)
{
    uint32_t Now;
    uint32_t Elapsed;

    s_LeftSpeed_mm_s = LeftSpeed_mm_s;
    s_RightSpeed_mm_s = RightSpeed_mm_s;

    Now = Timer_GetTick_ms();

    if (s_LeftBrakeState == SERVO_BRAKE_REVERSE)
    {
        Elapsed = Now - s_LeftBrakeStartMs;
        if ((Elapsed >= (uint32_t)SERVO_BRAKE_REVERSE_MS) ||
            ((Elapsed >= (uint32_t)SERVO_BRAKE_REVERSE_MIN_MS) &&
             (((float)s_LeftMotionSign * LeftSpeed_mm_s) <= SERVO_BRAKE_DONE_MM_S)))
        {
            s_LeftBrakeState = SERVO_BRAKE_HOLD;
            Servo_HoldLeft();
        }
    }

    if (s_RightBrakeState == SERVO_BRAKE_REVERSE)
    {
        Elapsed = Now - s_RightBrakeStartMs;
        if ((Elapsed >= (uint32_t)SERVO_BRAKE_REVERSE_MS) ||
            ((Elapsed >= (uint32_t)SERVO_BRAKE_REVERSE_MIN_MS) &&
             (((float)s_RightMotionSign * RightSpeed_mm_s) <= SERVO_BRAKE_DONE_MM_S)))
        {
            s_RightBrakeState = SERVO_BRAKE_HOLD;
            Servo_HoldRight();
        }
    }
}

int16_t Servo_GetTargetLeft(void)
{
    return s_LeftTarget;
}

int16_t Servo_GetTargetRight(void)
{
    return s_RightTarget;
}
