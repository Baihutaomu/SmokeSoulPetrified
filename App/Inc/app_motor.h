#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include "main.h"

#define MOTOR_SPEED_BREAK (-10000.0f)
#define MOTOR_SPEED_COAST 10000.0f

void Motor_Init(void);
void Motor_SetSpeed(float speed);
void Motor_SetAngle(float angle);
float Motor_GetFilteredSpeed(void);

void Motor_Tick(void);

#endif
