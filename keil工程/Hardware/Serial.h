#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdint.h>

/**
  * @file  Serial.h
  * @brief HC-05 蓝牙模块串口通信封装（USART2，PA2=TX，PA3=RX）。
  *
  * 默认参数：9600bps，8 数据位，1 停止位，无校验（与 HC-05 数据模式默认值一致）。
  * 接收采用 USART2 中断 + 环形缓冲，发送采用中断 + 环形缓冲，不阻塞主循环。
  * 上位机/Serial Bluetooth Terminal 发送的每条指令以 \n 或 \r 结尾。
  */

#define SERIAL_USART_BAUDRATE       9600

/**
  * @brief  初始化 USART2 及环形缓冲区，PA2 复用推挽输出、PA3 上拉输入。
  * @param  无
  * @return 无
  */
void Serial_Init(void);

/**
  * @brief  非阻塞读取一行完整指令（以 \r 或 \n 结尾）。
  * @param  Buffer    调用者提供的接收缓冲区，函数会把去掉换行符后的字符串写入其中，
  *                    并自动补 '\0'；Buffer 不能为 0。
  * @param  BufferSize 缓冲区总长度（字节），至少为 1；超长行会被截断到 BufferSize-1。
  * @return 读到完整一行时返回该行长度（不含 '\0'）；当前没有完整行时返回 0。
  * @note   必须在主循环中反复调用；接收字节与拼行在函数内部完成，支持一次收到多行。
  */
uint16_t Serial_ReadLine(char *Buffer, uint16_t BufferSize);

/**
  * @brief  发送一个字节（写入发送环形缓冲，立即返回）。
  * @param  Byte 要发送的字节，范围 0x00~0xFF。
  * @return 无
  * @note   若发送缓冲已满，本函数会等待空位，避免丢字节。
  */
void Serial_SendByte(uint8_t Byte);

/**
  * @brief  发送一个字节数组（写入发送环形缓冲）。
  * @param  Data   数据首地址，不能为 0。
  * @param  Length 要发送的字节数，范围 0~65535。
  * @return 无
  */
void Serial_SendArray(const uint8_t *Data, uint16_t Length);

/**
  * @brief  发送以 '\0' 结尾的字符串（写入发送环形缓冲）。
  * @param  String 字符串首地址，不能为 0。
  * @return 无
  */
void Serial_SendString(const char *String);

#endif
