#include "bsp_hwt101_port.h"

#include "bsp_hwt101.h"
#include "usart.h"

#include "bsp_console.h"

uint8_t hwt101_port_rxBuffer[64];

void HWT101_Port_Init(void)
{
  // 开启接收
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, hwt101_port_rxBuffer, 64);
  __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT); // 关闭接收一半中断
}

void HWT101_Port_Transmit(uint8_t *data, uint32_t length)
{
  HAL_UART_Transmit(&huart3, data, length, HAL_MAX_DELAY);
}

void HWT101_Port_ReceiveCallback(uint32_t length)
{
  // DEBUG 发送陀螺仪发送的内容
  // Console_Transmit(hwt101_port_rxBuffer, length);

  // 调用HWT101模块接收回调
  HWT101_ReceiveCallback(hwt101_port_rxBuffer, length);

  // 重新开启接收
  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, hwt101_port_rxBuffer, 64);
  __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT); // 关闭接收一半中断
}
