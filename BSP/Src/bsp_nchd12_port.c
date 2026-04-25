#include "bsp_nchd12_port.h"

#include "i2c.h"

#define NCHD12_ADDR 0x40

void NCHD12_Port_Init(void)
{

}

void NCHD12_Port_WriteReg(uint8_t addr, uint8_t data)
{
  uint8_t tx_buffer[2];
  tx_buffer[0] = addr;
  tx_buffer[1] = data;
  HAL_I2C_Master_Transmit(&hi2c3, NCHD12_ADDR, tx_buffer, 2, HAL_MAX_DELAY);
}

uint8_t NCHD12_Port_ReadReg(uint8_t addr)
{
  uint8_t data;
  HAL_I2C_Master_Transmit(&hi2c3, NCHD12_ADDR, &addr, 1, HAL_MAX_DELAY);
  HAL_I2C_Master_Receive(&hi2c3, NCHD12_ADDR, &data, 1, HAL_MAX_DELAY);
  return data;
}
