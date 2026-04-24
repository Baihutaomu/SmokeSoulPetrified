#ifndef BSP_HWT101_H
#define BSP_HWT101_H

#include "main.h"

void HWT101_Init(void);
float HWT101_GetYawSpeed(void);
float HWT101_GetYawSpeedOriginal(void);
float HWT101_GetYaw(void);
uint16_t HWT101_GetVersion(void);

void HWT101_ReceiveCallback(uint8_t *data, uint32_t length);

void HWT_Test(void);

#endif
