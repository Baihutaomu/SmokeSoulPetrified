#ifndef APP_PILOT_H
#define APP_PILOT_H

#include "main.h"

void Pilot_Start(float speed);
char *Pilot_GetCurModeName(void);

void Pilot_Process(void);
void Pilot_Tick(void);

#endif
