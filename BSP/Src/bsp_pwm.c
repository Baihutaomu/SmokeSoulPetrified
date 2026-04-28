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

void PWM_Set(TIM_HandleTypeDef* htimA, uint32_t channelA,
             TIM_HandleTypeDef* htimB, uint32_t channelB, int16_t duty)
{
  if(duty != PWM_COAST && duty != -PWM_COAST) {
    if(duty > PWM_DUTY_MAX) {
      duty = PWM_DUTY_MAX;
    }
    if(duty < -PWM_DUTY_MAX) {
      duty = -PWM_DUTY_MAX;
    }
    if(duty != 0) {
      if(duty > 0) {
        __HAL_TIM_SET_COMPARE(htimA, channelA,
          abs(duty * PWM_CCR_MAX / PWM_DUTY_MAX));
        __HAL_TIM_SET_COMPARE(htimB, channelB, 0);
      } else {
        __HAL_TIM_SET_COMPARE(htimA, channelA, 0);
        __HAL_TIM_SET_COMPARE(htimB, channelB,
          abs(duty * PWM_CCR_MAX / PWM_DUTY_MAX));
      }
    } else {
      __HAL_TIM_SET_COMPARE(htimA, channelA, 0);
      __HAL_TIM_SET_COMPARE(htimB, channelB, 0);
    }
  } else {
    __HAL_TIM_SET_COMPARE(htimA, channelA, PWM_CCR_MAX);
    __HAL_TIM_SET_COMPARE(htimB, channelB, PWM_CCR_MAX);
  }
}

void PWM_SetM1(int16_t duty)
{
  PWM_Set(&htim_M1A, TIM_CHANNEL_M1A,
          &htim_M1B, TIM_CHANNEL_M1B, (int16_t)-duty);
}

void PWM_SetM2(int16_t duty)
{
  PWM_Set(&htim_M2A, TIM_CHANNEL_M2A,
          &htim_M2B, TIM_CHANNEL_M2B, duty);
}
