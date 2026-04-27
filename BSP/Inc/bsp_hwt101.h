#ifndef BSP_HWT101_H
#define BSP_HWT101_H

#include "main.h"

#define HWT101_OUTPUT_RATE_0_2Hz  0x01
#define HWT101_OUTPUT_RATE_0_5Hz  0x02
#define HWT101_OUTPUT_RATE_1Hz    0x03
#define HWT101_OUTPUT_RATE_2Hz    0x04
#define HWT101_OUTPUT_RATE_5Hz    0x05
#define HWT101_OUTPUT_RATE_10Hz   0x06
#define HWT101_OUTPUT_RATE_20Hz   0x07
#define HWT101_OUTPUT_RATE_50Hz   0x08
#define HWT101_OUTPUT_RATE_100Hz  0x09
#define HWT101_OUTPUT_RATE_200Hz  0x0B
#define HWT101_OUTPUT_RATE_500Hz  0x0C
#define HWT101_OUTPUT_RATE_1000Hz 0x0D

void HWT101_Init(void);
void HWT101_SetOutputRate(uint8_t rate);
float HWT101_GetYawSpeed(void);
float HWT101_GetYawSpeedOriginal(void);
float HWT101_GetYaw(void);
uint16_t HWT101_GetVersion(void);

void HWT101_ReceiveCallback(uint8_t *data, uint32_t length);

void HWT_Test(void);

#endif
