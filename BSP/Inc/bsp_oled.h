#ifndef BSP_OLED_H
#define BSP_OLED_H

#include "main.h"

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Printf(uint8_t line, uint8_t columns, char *format, ...);

#endif
