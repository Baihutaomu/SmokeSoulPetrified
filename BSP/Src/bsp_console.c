#include "bsp_console.h"

#include "bsp_console_port.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "bsp_oled.h"
#include "algo_pid.h"

uint8_t console_receiveData[128];
uint8_t console_received;

// 其他模块的需要被指令修改的变量的声明
extern struct PID_t motor_pid_m1speed;
extern struct PID_t motor_pid_m2speed;
extern struct PID_t motor_pid_angle;

void Console_ParseCommand(void)
{
  float value = 0.0f;
  if(sscanf((char*)console_receiveData, "speedKp:%f", &value) == 1) {
    motor_pid_m1speed.kp = value;
    motor_pid_m2speed.kp = value;
  }
  if(sscanf((char*)console_receiveData, "speedKi:%f", &value) == 1) {
    motor_pid_m1speed.ki = value;
    motor_pid_m2speed.ki = value;
  }
  if(sscanf((char*)console_receiveData, "speedKd:%f", &value) == 1) {
    motor_pid_m1speed.kd = value;
    motor_pid_m2speed.kd = value;
  }
  if(sscanf((char*)console_receiveData, "angleKp:%f", &value) == 1) {
    motor_pid_angle.kp = value;
  }
  if(sscanf((char*)console_receiveData, "angleKi:%f", &value) == 1) {
    motor_pid_angle.ki = value;
  }
  if(sscanf((char*)console_receiveData, "angleKd:%f", &value) == 1) {
    motor_pid_angle.kd = value;
  }
}

void Console_Start(void)
{
  Console_Port_Init();
}

void Console_Transmit(uint8_t *data, uint32_t length)
{
  static uint8_t buffer[64];
  memcpy(buffer, data, length);
  Console_Port_Transmit(buffer, length);
}

void Console_Printf(const char *format, ...)
{
  static char string[128];
  va_list arg;
  va_start(arg, format);
  vsprintf(string, format, arg);
  va_end(arg);

  uint32_t length = 0;
  while(string[length] != '\0') {
    ++length;
  }

  Console_Port_Transmit((uint8_t*)string, length);
}

uint8_t *Console_GetReceiveData(void)
{
  return console_receiveData;
}

uint8_t Console_Received(void)
{
  uint8_t ret = 0;
  if(console_received) {
    console_received = 0;
    ret = 1;
  }
  return ret;
}

void Console_ReceiveCallback(uint8_t *data, uint32_t length)
{
  memcpy(console_receiveData, data, length);
  console_receiveData[length] = '\0';
  console_received = 1;

  Console_ParseCommand();
}
