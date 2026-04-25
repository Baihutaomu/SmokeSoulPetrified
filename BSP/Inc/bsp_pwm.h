#ifndef BSP_PWM_H
#define BSP_PWM_H

#include "main.h"

#define PWM_COAST 0x7FFF

void PWM_Start(void);
void PWM_SetM1(int16_t duty);
void PWM_SetM2(int16_t duty);

#endif
