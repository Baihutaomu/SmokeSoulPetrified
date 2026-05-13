#ifndef APP_COORDINATE_H
#define APP_COORDINATE_H

#include "main.h"

void Coordinate_Get(float *x, float *y);
float *Coordinate_GetXList(void);
float *Coordinate_GetYList(void);
uint32_t Coordinate_GetListSize(void);
void Coordinate_ClearList(void);
void Coordinate_EnableConsole(uint8_t state);

void Coordinate_Tick(void);

#endif
