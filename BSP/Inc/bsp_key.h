#ifndef BSP_KEY_H
#define BSP_KEY_H

#include "main.h"

#define KEY_1 0x01
#define KEY_2 0x02
#define KEY_3 0x04
#define KEY_4 0x08

void Key_Init(void);
uint8_t Key_Clicked(uint8_t key);
uint8_t Key_Pressed(uint8_t key);

void Key_Tick(void);

#endif
