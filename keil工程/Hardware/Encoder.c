#include "stm32f10x.h"
#include "Encoder.h"

#define ENCODER_PI                  3.14159265f
#define ENCODER_MM_PER_COUNT        (((ENCODER_PI * ENCODER_WHEEL_DIAMETER_MM) / (float)ENCODER_COUNTS_PER_WHEEL_REV) * ENCODER_DISTANCE_SCALE)

static int16_t  s_DeltaLeft = 0;
static int16_t  s_DeltaRight = 0;
static int32_t  s_TotalLeft = 0;
static int32_t  s_TotalRight = 0;
static float    s_DeltaLeft_mm = 0.0f;
static float    s_DeltaRight_mm = 0.0f;
static float    s_SpeedLeft_mm_s = 0.0f;
static float    s_SpeedRight_mm_s = 0.0f;

static void Encoder_TimerInit(TIM_TypeDef* TIMx)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_ICInitTypeDef TIM_ICInitStructure;

    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInitStructure.TIM_Period = 0xFFFF;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIMx, &TIM_TimeBaseInitStructure);

    TIM_ICStructInit(&TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
    TIM_ICInitStructure.TIM_ICFilter = 0x0F;
    TIM_ICInit(TIMx, &TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(TIMx, &TIM_ICInitStructure);

    TIM_EncoderInterfaceConfig(TIMx, TIM_EncoderMode_TI12, TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_SetCounter(TIMx, 0);
    TIM_Cmd(TIMx, ENABLE);
}

/**
  * @brief  初始化左右编码器接口。
  */
void Encoder_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3 | RCC_APB1Periph_TIM4, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    /* PA6/PA7：TIM3_CH1/CH2，上拉输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PB6/PB7：TIM4_CH1/CH2，上拉输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    Encoder_TimerInit(TIM3);
    Encoder_TimerInit(TIM4);

    Encoder_Reset();
}

void Encoder_Update(uint16_t DeltaTimeMs)
{
    int16_t RawLeft;
    int16_t RawRight;

    /* 读取并清零计数器：16 位计数值直接转 int16_t 即可得到带符号增量 */
    RawLeft = (int16_t)TIM_GetCounter(TIM3);
    TIM_SetCounter(TIM3, 0);
    RawRight = (int16_t)TIM_GetCounter(TIM4);
    TIM_SetCounter(TIM4, 0);

    s_DeltaLeft = (int16_t)(RawLeft * ENCODER_LEFT_SIGN);
    s_DeltaRight = (int16_t)(RawRight * ENCODER_RIGHT_SIGN);

    s_TotalLeft += (int32_t)s_DeltaLeft;
    s_TotalRight += (int32_t)s_DeltaRight;

    s_DeltaLeft_mm = (float)s_DeltaLeft * ENCODER_MM_PER_COUNT;
    s_DeltaRight_mm = (float)s_DeltaRight * ENCODER_MM_PER_COUNT;

    if (DeltaTimeMs == 0)
    {
        DeltaTimeMs = 1;
    }
    s_SpeedLeft_mm_s = s_DeltaLeft_mm * 1000.0f / (float)DeltaTimeMs;
    s_SpeedRight_mm_s = s_DeltaRight_mm * 1000.0f / (float)DeltaTimeMs;
}

int16_t Encoder_GetDeltaLeft(void)
{
    return s_DeltaLeft;
}

int16_t Encoder_GetDeltaRight(void)
{
    return s_DeltaRight;
}

int32_t Encoder_GetTotalLeft(void)
{
    return s_TotalLeft;
}

int32_t Encoder_GetTotalRight(void)
{
    return s_TotalRight;
}

float Encoder_GetDeltaLeft_mm(void)
{
    return s_DeltaLeft_mm;
}

float Encoder_GetDeltaRight_mm(void)
{
    return s_DeltaRight_mm;
}

float Encoder_GetSpeedLeft_mm_s(void)
{
    return s_SpeedLeft_mm_s;
}

float Encoder_GetSpeedRight_mm_s(void)
{
    return s_SpeedRight_mm_s;
}

void Encoder_Reset(void)
{
    s_DeltaLeft = 0;
    s_DeltaRight = 0;
    s_TotalLeft = 0;
    s_TotalRight = 0;
    s_DeltaLeft_mm = 0.0f;
    s_DeltaRight_mm = 0.0f;
    s_SpeedLeft_mm_s = 0.0f;
    s_SpeedRight_mm_s = 0.0f;
}
