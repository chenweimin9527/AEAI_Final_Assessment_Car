#include "stm32f10x.h"
#include "Serial.h"

#define SERIAL_RX_RING_SIZE         128
#define SERIAL_TX_RING_SIZE         256
#define SERIAL_LINE_MAX             64

static volatile uint8_t  s_RxRing[SERIAL_RX_RING_SIZE];
static volatile uint16_t s_RxHead = 0;
static volatile uint16_t s_RxTail = 0;

static volatile uint8_t  s_TxRing[SERIAL_TX_RING_SIZE];
static volatile uint16_t s_TxHead = 0;
static volatile uint16_t s_TxTail = 0;

static char     s_LineBuffer[SERIAL_LINE_MAX];
static uint16_t s_LineLength = 0;

/**
  * @brief  初始化 USART2 与环形缓冲区（9600 8N1）。
  */
void Serial_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    /* PA2：USART2_TX，复用推挽 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA3：USART2_RX，上拉输入 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = SERIAL_USART_BAUDRATE;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &USART_InitStructure);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART2, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    s_RxHead = 0;
    s_RxTail = 0;
    s_TxHead = 0;
    s_TxTail = 0;
    s_LineLength = 0;
}

void Serial_SendByte(uint8_t Byte)
{
    uint16_t Next;

    /* 缓冲满则等待发送中断腾出空位；9600bps 下 1 字节约 1ms */
    Next = (uint16_t)((s_TxHead + 1) % SERIAL_TX_RING_SIZE);
    while (Next == s_TxTail)
    {
        /* 等待发送中断消费数据 */
    }

    s_TxRing[s_TxHead] = Byte;
    s_TxHead = Next;
    USART_ITConfig(USART2, USART_IT_TXE, ENABLE);
}

void Serial_SendArray(const uint8_t *Data, uint16_t Length)
{
    uint16_t i;

    for (i = 0; i < Length; i++)
    {
        Serial_SendByte(Data[i]);
    }
}

void Serial_SendString(const char *String)
{
    if (String == 0)
    {
        return;
    }
    while (*String != '\0')
    {
        Serial_SendByte((uint8_t)(*String));
        String++;
    }
}

uint16_t Serial_ReadLine(char *Buffer, uint16_t BufferSize)
{
    uint8_t ch;
    uint16_t len;

    if ((Buffer == 0) || (BufferSize == 0))
    {
        return 0;
    }

    while (s_RxTail != s_RxHead)
    {
        ch = s_RxRing[s_RxTail];
        s_RxTail = (uint16_t)((s_RxTail + 1) % SERIAL_RX_RING_SIZE);

        if ((ch == '\r') || (ch == '\n'))
        {
            if (s_LineLength > 0)
            {
                len = s_LineLength;
                if (len >= BufferSize)
                {
                    len = (uint16_t)(BufferSize - 1);
                }
                {
                    uint16_t i;
                    for (i = 0; i < len; i++)
                    {
                        Buffer[i] = s_LineBuffer[i];
                    }
                }
                Buffer[len] = '\0';
                s_LineLength = 0;
                return len;
            }
            /* 连续的 \r\n 只算一个换行，直接忽略空行 */
            continue;
        }

        if (s_LineLength < (SERIAL_LINE_MAX - 1))
        {
            s_LineBuffer[s_LineLength] = (char)ch;
            s_LineLength++;
        }
    }

    return 0;
}

/**
  * @brief  USART2 中断服务：接收字节入队，发送缓冲非空则继续发送。
  */
void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        uint8_t ch = (uint8_t)USART_ReceiveData(USART2);
        uint16_t next = (uint16_t)((s_RxHead + 1) % SERIAL_RX_RING_SIZE);
        if (next != s_RxTail)
        {
            s_RxRing[s_RxHead] = ch;
            s_RxHead = next;
        }
    }

    if (USART_GetITStatus(USART2, USART_IT_TXE) != RESET)
    {
        if (s_TxTail != s_TxHead)
        {
            USART_SendData(USART2, s_TxRing[s_TxTail]);
            s_TxTail = (uint16_t)((s_TxTail + 1) % SERIAL_TX_RING_SIZE);
        }
        else
        {
            USART_ITConfig(USART2, USART_IT_TXE, DISABLE);
        }
    }
}
