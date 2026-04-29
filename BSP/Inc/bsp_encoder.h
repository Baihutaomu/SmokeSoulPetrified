#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include "main.h"

void Encoder_Start(void);
float Encoder_GetM1Speed(void);
float Encoder_GetM2Speed(void);
float Encoder_GetDistance(void);
void Encoder_SetDistance(float distance);

void Encoder_Update(float dt);

#endif
