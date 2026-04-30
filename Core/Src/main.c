/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
extern struct PID_t motor_pid_angle;
extern float Coordinate_x;
extern float Coordinate_y;
extern float Coordinate_lineX[128];
extern float Coordinate_lineY[128];
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM8_Init();
  MX_TIM12_Init();
  MX_TIM7_Init();
  MX_USART3_UART_Init();
  MX_USART1_UART_Init();
  MX_I2C3_Init();
  MX_I2C1_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */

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

  // 开启主Tick
  HAL_TIM_Base_Start_IT(&htim7);


  // OLED测试
  // OLED_Printf(1, 1, "Hello World");
  // OLED_Printf(2, 1, "    K1 K2 K3 K4 ");
  // OLED_Printf(3, 1, "p:");
  // OLED_Printf(4, 1, "n:");

  // 按键测试
  // uint8_t n_k1 = 0;
  // uint8_t n_k2 = 0;
  // uint8_t n_k3 = 0;
  // uint8_t n_k4 = 0;

  // PWM测试
  // int16_t pwm1 = 0;
  // int16_t pwm2 = 0;

  // OLED_Printf(1, 1, "Hello PWM");

  // 串口测试
  // OLED_Printf(1, 1, "Hello Serial");

  // 陀螺仪测试
  // OLED_Printf(1, 1, "Hello HWT101");
  //
  // // 进行一个的延时
  // HAL_Delay(2000);
  //
  // HWT_Test();

  // float v1_t = 0.0f, v2_t = 0.0f;
  // float v1_c, v2_c;

  uint32_t gray = 0xA5;

  // OLED_Printf(1, 1, "Hello Motor");

  // PWM_SetM1(200);

  OLED_Printf(1, 1, "Hello Grayscale");

  // PWM_SetM2(200);

  // Motor_SetSpeed(0.5f);

  // 测试循迹
  Tracking_Start();

  // Motor_SetSpeed(0.1f);
  //
  // HAL_Delay(10000);
  //
  // Motor_SetSpeed(0.0f);

  // OLED_Printf(2, 1, "%f", Encoder_GetDistance());

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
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

    // 读取编码器
    // v1_c = Encoder_GetM1Speed();
    // v2_c = Encoder_GetM2Speed();

    // 读取灰度传感器
    // gray = NCHD12_GetValue();

    // 设定目标值
    // Motor_SetSpeed(v1_t);

    // OLED_Printf(3, 5, "%d  %d  %d  %d", Key_Pressed(KEY_1), Key_Pressed(KEY_2), Key_Pressed(KEY_3), Key_Pressed(KEY_4));
    // OLED_Printf(4, 5, "%d", n_k1);
    // OLED_Printf(4, 8, "%d", n_k2);
    // OLED_Printf(4, 11, "%d", n_k3);
    // OLED_Printf(4, 14, "%d", n_k4);

    // OLED_Printf(2, 1, "os: %+09.4f", HWT101_GetYawSpeedOriginal());
    // OLED_Printf(3, 1, "s:  %+09.4f", HWT101_GetYawSpeed());
    // OLED_Printf(4, 1, "y:  %+09.4f", HWT101_GetYaw());

    // OLED_Printf(2, 1, "T  %+05.2f  %+05.2f", v1_t, v2_t);
    // OLED_Printf(3, 1, "C  %+05.2f  %+05.2f", v1_c, v2_c);

    // OLED_Printf(2, 1, "kp:%+06.1f", motor_pid_angle.kp);
    // OLED_Printf(3, 1, "ki:%+06.1f", motor_pid_angle.ki);
    // OLED_Printf(4, 1, "kd:%+06.1f", motor_pid_angle.kd);

    // OLED_Printf(2, 1, "Tar:%+06.1f", motor_pid_angle.target);
    // OLED_Printf(3, 1, "Act:%+06.1f", motor_pid_angle.current);

    // char num[20];
    // itoa(gray, num, 2);
    // OLED_Printf(2, 1, "0x%04X", gray);
    // OLED_Printf(3, 1, "%s", num);
    // OLED_Printf(4, 1, "???");

    OLED_Printf(2, 1, "v:%+06.3f", Tracking_GetValue());
    OLED_Printf(3, 1, "x:%+06.3f", Coordinate_x);
    OLED_Printf(4, 1, "y:%+06.3f", Coordinate_y);

    HAL_Delay(10);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
// #define list_size 10

void Main_Tick(void)
{
  static uint32_t counter1 = 0, counter2 = 0;
  // static const uint32_t delta = 10;
  // static float v2 = 0.0f;
  // static float m2 = 0.0f;
  // static float l2 = 0.0f;
  // static const float alpha = 0.1f;
  // static float list_v[list_size];
  //
  // if(++counter1 >= delta) {
  //   counter1 = 0;
  //   Encoder_Update((float)delta / 1000.0f);
  //
  //   // 原始数据
  //   v2 = Encoder_GetM2Speed();
  //
  //   // 均值滤波
  //   float sum = 0.0f;
  //   for(uint8_t i = list_size - 1; i > 0; --i) {
  //     list_v[i] = list_v[i - 1];
  //     sum += list_v[i];
  //   }
  //   list_v[0] = v2;
  //   sum += list_v[0];
  //   m2 = sum / (float)list_size;
  //
  //   // 低通滤波
  //   l2 = l2 * (1.0f - alpha) + alpha * v2;
  // }
  //

  // if(++counter2 >= 1000) {
  //   counter2 = 0;
  //   ++counter1;
  //   Console_Printf("point:%f:%f\r\n",
  //                  (float)counter1 / 100.0f, (float)counter1 / 100.0f);
  // }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
