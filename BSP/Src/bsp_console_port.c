#include "bsp_console_port.h"

#include "bsp_console.h"
#include "usart.h"
#include <string.h>

#define RX_BUFFER_SIZE 128

uint8_t console_port_rxBuffer[RX_BUFFER_SIZE];

void Console_Port_Init(void)
{
  HAL_UARTEx_ReceiveToIdle_DMA(&huart5, console_port_rxBuffer, RX_BUFFER_SIZE);
  __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT); // 关闭接收一半中断
}

void Console_Port_Transmit(uint8_t *data, uint32_t length)
{
  HAL_UART_Transmit_DMA(&huart5, data, length);
}

void Console_Port_ReceiveCallback(uint32_t length)
{
  Console_ReceiveCallback(console_port_rxBuffer, length);
  HAL_UARTEx_ReceiveToIdle_DMA(&huart5, console_port_rxBuffer, RX_BUFFER_SIZE);
  __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT); // 关闭接收一半中断
}
