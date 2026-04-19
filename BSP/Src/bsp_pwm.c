#include "bsp_pwm.h"

#include "tim.h"
#include <stdlib.h>

#define htim_M1A htim1
#define TIM_CHANNEL_M1A TIM_CHANNEL_2
#define htim_M1B htim8
#define TIM_CHANNEL_M1B TIM_CHANNEL_3
#define htim_M2A htim1
#define TIM_CHANNEL_M2A TIM_CHANNEL_3
#define htim_M2B htim12
#define TIM_CHANNEL_M2B TIM_CHANNEL_2

#define PWM_DUTY_MAX 1000
#define PWM_CCR_MAX 1000

void PWM_Start(void)
{
  HAL_TIM_PWM_Start(&htim_M1A, TIM_CHANNEL_M1A);
  HAL_TIM_PWM_Start(&htim_M1B, TIM_CHANNEL_M1B);
  HAL_TIM_PWM_Start(&htim_M2A, TIM_CHANNEL_M2A);
  HAL_TIM_PWM_Start(&htim_M2B, TIM_CHANNEL_M2B);
}

void PWM_SetM1(int16_t duty)
{
  if(duty != PWM_BREAK) {
    if(duty > PWM_DUTY_MAX) {
      duty = PWM_DUTY_MAX;
    }
    if(duty < -PWM_DUTY_MAX) {
      duty = -PWM_DUTY_MAX;
    }
    if(duty != 0) {
      if(duty > 0) {
        __HAL_TIM_SET_COMPARE(&htim_M1A, TIM_CHANNEL_M1A,
          abs(duty * PWM_CCR_MAX / PWM_DUTY_MAX));
        __HAL_TIM_SET_COMPARE(&htim_M1B, TIM_CHANNEL_M1B, 0);
      } else {
        __HAL_TIM_SET_COMPARE(&htim_M1A, TIM_CHANNEL_M1A, 0);
        __HAL_TIM_SET_COMPARE(&htim_M1B, TIM_CHANNEL_M1B,
          abs(duty * PWM_CCR_MAX / PWM_DUTY_MAX));
      }
    } else {
      __HAL_TIM_SET_COMPARE(&htim_M1A, TIM_CHANNEL_M1A, 0);
      __HAL_TIM_SET_COMPARE(&htim_M1B, TIM_CHANNEL_M1B, 0);
    }
  } else {
    __HAL_TIM_SET_COMPARE(&htim_M1A, TIM_CHANNEL_M1A, PWM_CCR_MAX);
    __HAL_TIM_SET_COMPARE(&htim_M1B, TIM_CHANNEL_M1B, PWM_CCR_MAX);
  }
}

void PWM_SetM2(int16_t duty)
{
  if(duty != PWM_BREAK) {
    if(duty > PWM_DUTY_MAX) {
      duty = PWM_DUTY_MAX;
    }
    if(duty < -PWM_DUTY_MAX) {
      duty = -PWM_DUTY_MAX;
    }
    if(duty != 0) {
      if(duty > 0) {
        __HAL_TIM_SET_COMPARE(&htim_M2A, TIM_CHANNEL_M2A,
          abs(duty * PWM_CCR_MAX / PWM_DUTY_MAX));
        __HAL_TIM_SET_COMPARE(&htim_M2B, TIM_CHANNEL_M2B, 0);
      } else {
        __HAL_TIM_SET_COMPARE(&htim_M2A, TIM_CHANNEL_M2A, 0);
        __HAL_TIM_SET_COMPARE(&htim_M2B, TIM_CHANNEL_M2B,
          abs(duty * PWM_CCR_MAX / PWM_DUTY_MAX));
      }
    } else {
      __HAL_TIM_SET_COMPARE(&htim_M2A, TIM_CHANNEL_M2A, 0);
      __HAL_TIM_SET_COMPARE(&htim_M2B, TIM_CHANNEL_M2B, 0);
    }
  } else {
    __HAL_TIM_SET_COMPARE(&htim_M2A, TIM_CHANNEL_M2A, PWM_CCR_MAX);
    __HAL_TIM_SET_COMPARE(&htim_M2B, TIM_CHANNEL_M2B, PWM_CCR_MAX);
  }
}
