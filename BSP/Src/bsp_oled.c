#include "bsp_oled.h"

#include "bsp_oled_port.h"
#include "bsp_oled_font.h"
#include <stdio.h>
#include <stdarg.h>

void OLED_Init(void)
{
  OLED_Port_Init(); // 初始化通信接口

  HAL_Delay(100);   // 上电延时

  OLED_Port_WriteCommand(0xAE); // 设置显示开启/关闭，0xAE关闭，0xAF开启

  OLED_Port_WriteCommand(0xD5); // 设置显示时钟分频比/振荡器频率
  OLED_Port_WriteCommand(0x80); // 0x00~0xFF

  OLED_Port_WriteCommand(0xA8); // 设置多路复用率
  OLED_Port_WriteCommand(0x3F); // 0x0E~0x3F

  OLED_Port_WriteCommand(0xD3); // 设置显示偏移
  OLED_Port_WriteCommand(0x00); // 0x00~0x7F

  OLED_Port_WriteCommand(0x40); // 设置显示开始行，0x40~0x7F

  OLED_Port_WriteCommand(0xA1); // 设置左右方向，0xA1正常，0xA0左右反置

  OLED_Port_WriteCommand(0xC8); // 设置上下方向，0xC8正常，0xC0上下反置

  OLED_Port_WriteCommand(0xDA); // 设置COM引脚硬件配置
  OLED_Port_WriteCommand(0x12);

  OLED_Port_WriteCommand(0x81); // 设置对比度
  OLED_Port_WriteCommand(0xCF); // 0x00~0xFF

  OLED_Port_WriteCommand(0xD9); // 设置预充电周期
  OLED_Port_WriteCommand(0xF1);

  OLED_Port_WriteCommand(0xDB); // 设置VCOMH取消选择级别
  OLED_Port_WriteCommand(0x30);

  OLED_Port_WriteCommand(0xA4); // 设置整个显示打开/关闭

  OLED_Port_WriteCommand(0xA6); // 设置正常/反色显示，0xA6正常，0xA7反色

  OLED_Port_WriteCommand(0x8D); // 设置充电泵
  OLED_Port_WriteCommand(0x14);

  HAL_Delay(100);   // 再延时一下

  OLED_Clear();

  OLED_Port_WriteCommand(0xAF);	// 开启显示
}

void OLED_SetCursor(uint8_t page, uint8_t x)
{
  OLED_Port_WriteCommand(0xB0 | page);
  OLED_Port_WriteCommand(0x10 | ((x & 0xF0) >> 4));
  OLED_Port_WriteCommand(0x00 | (x & 0x0F));
}

void OLED_Clear(void)
{
  static uint8_t empty[128];
  for(uint8_t i = 0; i < 8; ++i) {
    OLED_SetCursor(i, 0);
    OLED_Port_WriteData(empty, 128);
  }
}

void OLED_Printf(uint8_t line, uint8_t columns, char *format, ...)
{
  char string[32];
  va_list arg;
  va_start(arg, format);
  vsprintf(string, format, arg);
  va_end(arg);

  for(uint8_t i = 0; string[i] != '\0'; ++i) {
    OLED_SetCursor((line - 1) * 2, (columns - 1 + i) * 8);
    OLED_Port_WriteData(OLED_Font[string[i] - ' '], 8);
    OLED_SetCursor((line - 1) * 2 + 1, (columns - 1 + i) * 8);
    OLED_Port_WriteData(OLED_Font[string[i] - ' '] + 8, 8);
  }
}
