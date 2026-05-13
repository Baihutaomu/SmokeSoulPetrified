#ifndef APP_NAVIGATION_H
#define APP_NAVIGATION_H

#include "main.h"

void Navigation_MotorControlStart(void);
void Navigation_MotorControlStop(void);
void Navigation_SetSpeed(float speed);
void Navigation_SetTarget(float x_tar, float y_tar, float angle_tar, float r);
uint8_t Navigation_ReachTarget(void);

void Navigation_Tick(void);

#endif
