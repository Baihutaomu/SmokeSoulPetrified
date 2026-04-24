#ifndef BSP_HWT101_PORT_H
#define BSP_HWT101_PORT_H

#include "main.h"

void HWT101_Port_Init(void);
void HWT101_Port_Transmit(uint8_t *data, uint32_t length);
void HWT101_Port_ReceiveCallback(uint32_t length);

#endif
