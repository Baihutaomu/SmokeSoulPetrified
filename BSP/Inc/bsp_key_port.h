#ifndef BSP_KEY_PORT_H
#define BSP_KEY_PORT_H

#include "main.h"

/*
#define KEY1_GPIO_Port GPIOC
#define KEY1_Pin GPIO_PIN_13
#define KEY2_GPIO_Port GPIOC
#define KEY2_Pin GPIO_PIN_14
#define KEY3_GPIO_Port GPIOC
#define KEY3_Pin GPIO_PIN_15
#define KEY4_GPIO_Port GPIOC
#define KEY4_Pin GPIO_PIN_2
*/

#define KEY_PRESSED 0

void Key_Port_Init(void);
uint8_t Key_Port_ReadPin(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin);

#endif
