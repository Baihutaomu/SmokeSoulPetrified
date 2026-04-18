#ifndef BSP_OLED_PORT_H
#define BSP_OLED_PORT_H

#include "main.h"

void OLED_Port_Init(void);
void OLED_Port_WriteCommand(uint8_t command);
void OLED_Port_WriteData(const uint8_t *data, uint8_t length);

#endif
