#include "bsp_key_port.h"

void Key_Port_Init(void)
{

}

uint8_t Key_Port_ReadPin(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin)
{
  return HAL_GPIO_ReadPin(GPIOx, GPIO_Pin);
}
