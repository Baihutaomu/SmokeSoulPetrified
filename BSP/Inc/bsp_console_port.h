#ifndef BSP_CONSOLE_PORT_H
#define BSP_CONSOLE_PORT_H

#include "main.h"

void Console_Port_Init(void);
void Console_Port_Transmit(uint8_t *data, uint32_t length);
void Console_Port_ReceiveCallback(uint32_t length);

#endif
