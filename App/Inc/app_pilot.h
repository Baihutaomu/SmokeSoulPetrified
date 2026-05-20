#ifndef APP_PILOT_H
#define APP_PILOT_H

#include "main.h"

void Pilot_Start(float speed, int8_t n);
int8_t Pilot_GetN(void);
char *Pilot_GetCurModeName(void);

void Pilot_Process(void);
void Pilot_Tick(void);

#endif
