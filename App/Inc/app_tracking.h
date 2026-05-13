#ifndef APP_TRACKING_H
#define APP_TRACKING_H

#include "main.h"

void Tracking_MotorControlStart(float speed);
void Tracking_MotorControlStop(void);
uint8_t Tracking_IsTrustworthy(void);
float Tracking_GetValue(void);
float Tracking_GetSenserDistance(void);
uint8_t Tracking_FindLine(void);

void Tracking_Tick(void);

#endif
