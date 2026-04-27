#include "bsp_nchd12.h"

#include "bsp_nchd12_port.h"

#define NCHD12_REG_InputPort0             0x00
#define NCHD12_REG_InputPort1             0x01
#define NCHD12_REG_OutputPort0            0x02
#define NCHD12_REG_OutputPort1            0x03
#define NCHD12_REG_PolarityInversionPort0 0x04
#define NCHD12_REG_PolarityInversionPort1 0x05
#define NCHD12_REG_ConfigurationPort0     0x06
#define NCHD12_REG_ConfigurationPort1     0x07

void NCHD12_Init(void)
{
  NCHD12_Port_Init();
}

uint16_t NCHD12_GetValue(void)
{
  uint16_t value = 0;

  value |= NCHD12_Port_ReadReg(NCHD12_REG_InputPort0);
  value |= ((NCHD12_Port_ReadReg(NCHD12_REG_InputPort1) & 0x0F) << 8);

  return value;
}
