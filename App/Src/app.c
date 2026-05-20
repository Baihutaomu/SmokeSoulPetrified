#include "app.h"

#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "bsp_key.h"
#include "bsp_oled.h"
#include "bsp_pwm.h"
#include "bsp_encoder.h"
#include "bsp_console.h"
#include "bsp_hwt101.h"
#include "bsp_nchd12.h"
#include "algo_pid.h"
#include "app_motor.h"
#include "app_tracking.h"
#include <stdlib.h>
#include "app_coordinate.h"
#include "app_navigation.h"
#include "app_pilot.h"
#include "bsp_can.h"

void App_Init(void)
{
  // OLED初始化
  OLED_Init();
  // 开启PWM
  PWM_Start();
  // 开启编码器
  Encoder_Start();
  // 开启串口
  Console_Start();
  // 初始化陀螺仪
  HWT101_Init();
  // 初始化灰度传感器
  NCHD12_Init();
  // 初始化CAN
  CAN_Init();
  // 开启主Tick
  HAL_TIM_Base_Start_IT(&htim7);

  int8_t n = 1;
  while(!Key_Clicked(KEY_3)) {
    if(Key_Clicked(KEY_1)) {
      if(n < 10) ++n;
    }
    if(Key_Clicked(KEY_2)) {
      if(n > -1) --n;
    }
    OLED_Printf(1, 1, "Num: %d  ", n);
  }

  Pilot_Start(0.15f, n);
}

void App_Process(void)
{
  if(Key_Clicked(KEY_1)) {
    // ++n_k1;
    // if(pwm1 < 1000) pwm1 += 10;
  }
  if(Key_Clicked(KEY_2)) {
    // ++n_k2;
    // if(pwm1 > -1000) pwm1 -= 10;
  }
  if(Key_Clicked(KEY_3)) {
    // ++n_k3;
    // if(pwm2 < 1000) pwm2 += 10;
    // v1_t += 0.1f;
  }
  if(Key_Clicked(KEY_4)) {
    // ++n_k4;
    // if(pwm2 > -1000) pwm2 -= 10;
    // v1_t -= 0.1f;
  }

  Pilot_Process();

  OLED_Printf(1, 1, "Num: %d  ", Pilot_GetN());
  OLED_Printf(2, 1, "Mode: %s", Pilot_GetCurModeName());
}

void App_Tick(void)
{
  Key_Tick();

  Pilot_Tick();
  Navigation_Tick();
  Tracking_Tick();
  Motor_Tick();
  Coordinate_Tick();
}
