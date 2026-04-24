#ifndef BSP_CONSOLE_H
#define BSP_CONSOLE_H

#include "main.h"

void Console_Start(void);
void Console_Transmit(uint8_t *data, uint32_t length);
void Console_Printf(const char *format, ...);
uint8_t *Console_GetReceiveData(void);
uint8_t Console_Received(void);

void Console_ReceiveCallback(uint8_t *data, uint32_t length);

#endif
