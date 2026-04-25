#ifndef BSP_NCHD12_PORT_H
#define BSP_NCHD12_PORT_H

#include "main.h"

void NCHD12_Port_Init(void);
void NCHD12_Port_WriteReg(uint8_t addr, uint8_t data);
uint8_t NCHD12_Port_ReadReg(uint8_t addr);

#endif
