#include "bsp_oled_port.h"

#include "i2c.h"

#define OLED_I2C_ADDR 0x78

void OLED_Port_Init(void)
{

}

void OLED_Port_WriteCommand(uint8_t command)
{
  uint8_t buf[2] = {0x00, command};
  HAL_I2C_Master_Transmit(&hi2c2, OLED_I2C_ADDR, buf, 2, HAL_MAX_DELAY);
}

void OLED_Port_WriteData(const uint8_t *data, uint8_t length)
{
  uint8_t buf[256] = {0x40};
  for(uint8_t i = 0; i < length; i++) {
    buf[i + 1] = data[i];
  }
  HAL_I2C_Master_Transmit(&hi2c2, OLED_I2C_ADDR, buf, length + 1, HAL_MAX_DELAY);
}
