#include "stm32f10x.h"
#include "JY61P.h"

#define JY61P_FRAME_LEN             11
#define JY61P_HEADER                0x55
#define JY61P_ANGLE_FRAME           0x53

static volatile float s_Roll = 0.0f;
static volatile float s_Pitch = 0.0f;
static volatile float s_Yaw = 0.0f;
static volatile uint8_t s_Online = 0;

static uint8_t s_Frame[JY61P_FRAME_LEN];
static uint8_t s_FrameIndex = 0;

static void JY61P_ParseByte(uint8_t Byte)
{
    uint8_t i;
    uint8_t Sum = 0;

    if (s_FrameIndex == 0)
    {
        if (Byte == JY61P_HEADER)
        {
            s_Frame[0] = Byte;
            s_FrameIndex = 1;
        }
        return;
    }

    if (s_FrameIndex == 1)
    {
        if (Byte == JY61P_ANGLE_FRAME)
        {
            s_Frame[1] = Byte;
            s_FrameIndex = 2;
        }
        else if (Byte == JY61P_HEADER)
        {
            /* 其它帧类型或噪声后重新同步帧头 */
            s_Frame[0] = JY61P_HEADER;
            s_FrameIndex = 1;
        }
        else
        {
            s_FrameIndex = 0;
        }
        return;
    }

    s_Frame[s_FrameIndex] = Byte;
    s_FrameIndex++;

    if (s_FrameIndex >= JY61P_FRAME_LEN)
    {
        for (i = 0; i < (JY61P_FRAME_LEN - 1); i++)
        {
            Sum = (uint8_t)(Sum + s_Frame[i]);
        }

        if (Sum == s_Frame[10])
        {
            int16_t RawRoll;
            int16_t RawPitch;
            int16_t RawYaw;

            RawRoll  = (int16_t)((uint16_t)s_Frame[2] | ((uint16_t)s_Frame[3] << 8));
            RawPitch = (int16_t)((uint16_t)s_Frame[4] | ((uint16_t)s_Frame[5] << 8));
            RawYaw   = (int16_t)((uint16_t)s_Frame[6] | ((uint16_t)s_Frame[7] << 8));

            s_Roll  = (float)RawRoll  * 180.0f / 32768.0f;
            s_Pitch = (float)RawPitch * 180.0f / 32768.0f;
            s_Yaw   = (float)RawYaw   * 180.0f / 32768.0f;
            s_Online = 1;
        }
        s_FrameIndex = 0;
    }
}

/**
  * @brief  初始化 USART1 与 JY61P 协议解析器。
  */
void JY61P_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9：USART1_TX，复用推挽 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10：USART1_RX，上拉输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = JY61P_USART_BAUDRATE;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    s_FrameIndex = 0;
    s_Online = 0;
    s_Roll = 0.0f;
    s_Pitch = 0.0f;
    s_Yaw = 0.0f;
}

/**
  * @brief  USART1 接收中断：逐字节送入 JY61P 帧解析状态机。
  */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t ch = (uint8_t)USART_ReceiveData(USART1);
        JY61P_ParseByte(ch);
    }
}

uint8_t JY61P_IsOnline(void)
{
    return s_Online;
}

void JY61P_GetAngles(float *Roll, float *Pitch, float *Yaw)
{
    if (Roll != 0)
    {
        *Roll = s_Roll;
    }
    if (Pitch != 0)
    {
        *Pitch = s_Pitch;
    }
    if (Yaw != 0)
    {
        *Yaw = s_Yaw;
    }
}

float JY61P_GetYaw(void)
{
    return s_Yaw;
}

float JY61P_GetRoll(void)
{
    return s_Roll;
}

float JY61P_GetPitch(void)
{
    return s_Pitch;
}
