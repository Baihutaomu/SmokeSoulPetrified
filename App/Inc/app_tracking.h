#ifndef APP_TRACKING_H
#define APP_TRACKING_H

#include "main.h"

void Tracking_Start(void);
uint8_t Tracking_IsTrustworthy(void);
float Tracking_GetValue(void);
float Tracking_GetSenserDistance(void);

void Tracking_Tick(void);

float Tracking_GetOutput(void);

#endif
