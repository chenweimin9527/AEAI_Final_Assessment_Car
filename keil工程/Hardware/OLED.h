#ifndef __OLED_H
#define __OLED_H

#include <stdint.h>
#include "OLED_Data.h"

/*参数宏定义*********************/

/*FontSize参数取值*/
/*此参数值不仅用于判断，而且用于计算横向字符偏移，默认值为字体像素宽度*/
#define OLED_8X16				8
#define OLED_6X8				6

/*IsFilled参数数值*/
#define OLED_UNFILLED			0
#define OLED_FILLED				1

/*********************参数宏定义*/


/*函数声明*********************/

/*初始化函数*/
void OLED_Init(void);

/*更新函数*/
void OLED_Update(void);
void OLED_UpdateArea(int16_t X, int16_t Y, uint8_t Width, uint8_t Height);

/*显存控制函数*/
void OLED_Clear(void);
void OLED_ClearArea(int16_t X, int16_t Y, uint8_t Width, uint8_t Height);
void OLED_Reverse(void);
void OLED_ReverseArea(int16_t X, int16_t Y, uint8_t Width, uint8_t Height);

/*显示函数*/
void OLED_ShowChar(int16_t X, int16_t Y, char Char, uint8_t FontSize);
void OLED_ShowString(int16_t X, int16_t Y, char *String, uint8_t FontSize);
void OLED_ShowNum(int16_t X, int16_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowSignedNum(int16_t X, int16_t Y, int32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowHexNum(int16_t X, int16_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowBinNum(int16_t X, int16_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize);
void OLED_ShowFloatNum(int16_t X, int16_t Y, double Number, uint8_t IntLength, uint8_t FraLength, uint8_t FontSize);
void OLED_ShowImage(int16_t X, int16_t Y, uint8_t Width, uint8_t Height, const uint8_t *Image);
void OLED_Printf(int16_t X, int16_t Y, uint8_t FontSize, char *format, ...);

/**
  * @brief  在 OLED 上显示小车当前执行的中文动作、速度、左右轮输出、航向与位置。
  * @param  CommandName       当前动作中文名称（UTF-8，如 "前进"、"后退"、"左转"、"右转"、"停止"、"导航"），
  *                           必须是 OLED_Data.c 中已定义字模的汉字，最多 4 个汉字。
  * @param  SetSpeedPercent   当前设定速度百分比，范围 0~100，显示在“速度:xxx%”一行。
  * @param  LeftWheelPercent  左轮实际目标转速百分比，范围 -100~+100，带正负号显示。
  * @param  RightWheelPercent 右轮实际目标转速百分比，范围 -100~+100，带正负号显示。
  * @param  YawDeg            当前航向角，单位度，范围约 -180~+180，显示为整数。
  * @param  X_mm              当前 X 坐标，单位 mm（内部换算成 cm 显示）。
  * @param  Y_mm              当前 Y 坐标，单位 mm（内部换算成 cm 显示）。
  * @return 无
  * @note   本函数只负责清屏、写入显存并调用 OLED_Update() 刷新到屏幕，不参与运动控制；
  *         调用一次即可完整更新一屏（约 4 行内容），建议每 100ms 调用一次。
  */
void OLED_ShowCarStatus(const char *CommandName,
                        int16_t SetSpeedPercent,
                        int16_t LeftWheelPercent,
                        int16_t RightWheelPercent,
                        float YawDeg,
                        float X_mm,
                        float Y_mm);

/*绘图函数*/
void OLED_DrawPoint(int16_t X, int16_t Y);
uint8_t OLED_GetPoint(int16_t X, int16_t Y);
void OLED_DrawLine(int16_t X0, int16_t Y0, int16_t X1, int16_t Y1);
void OLED_DrawRectangle(int16_t X, int16_t Y, uint8_t Width, uint8_t Height, uint8_t IsFilled);
void OLED_DrawTriangle(int16_t X0, int16_t Y0, int16_t X1, int16_t Y1, int16_t X2, int16_t Y2, uint8_t IsFilled);
void OLED_DrawCircle(int16_t X, int16_t Y, uint8_t Radius, uint8_t IsFilled);
void OLED_DrawEllipse(int16_t X, int16_t Y, uint8_t A, uint8_t B, uint8_t IsFilled);
void OLED_DrawArc(int16_t X, int16_t Y, uint8_t Radius, int16_t StartAngle, int16_t EndAngle, uint8_t IsFilled);

/*********************函数声明*/

#endif


/*****************江协科技|版权所有****************/
/*****************jiangxiekeji.com*****************/
