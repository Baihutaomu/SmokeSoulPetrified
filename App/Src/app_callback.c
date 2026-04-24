#include "main.h"
#include "bsp_key.h"
#include "bsp_hwt101_port.h"
#include "bsp_console_port.h"

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == TIM7) {    // 主Tick中断，每1ms执行一次
    Key_Tick();

    Main_Tick();
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if(huart->Instance == USART1) {
    Console_Port_ReceiveCallback(Size);
  }
  if(huart->Instance == USART3) {
    HWT101_Port_ReceiveCallback(Size);
  }
}
