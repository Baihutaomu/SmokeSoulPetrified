#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include "main.h"

void Motor_Init(void);
void Motor_SetSpeed(float speed);
void Motor_SetAngle(float angle);

void Motor_Tick(void);

#endif
