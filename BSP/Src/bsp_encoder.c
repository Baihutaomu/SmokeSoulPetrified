#include "bsp_encoder.h"

#include "tim.h"

#define htim_E1 htim2
#define htim_E2 htim3

#define ENCODER_CIRCUMFERENCE 0.2047f

float encoder_m1speed;
float encoder_m2speed;
float encoder_distance;
float encoder_angle;

void Encoder_Start(void)
{
  HAL_TIM_Encoder_Start(&htim_E1, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim_E2, TIM_CHANNEL_ALL);
}

float Encoder_GetM1Speed(void)
{
  return encoder_m1speed;
}

float Encoder_GetM2Speed(void)
{
  return encoder_m2speed;
}

float Encoder_GetDistance(void)
{
  return encoder_distance;
}

void Encoder_SetDistance(float distance)
{
  encoder_distance = distance;
}

void Encoder_Update(float dt)
{
  int16_t count1 = __HAL_TIM_GET_COUNTER(&htim_E1);
  int16_t count2 = __HAL_TIM_GET_COUNTER(&htim_E2);

  encoder_m1speed = -(float)count1 / 1456.0f / dt * ENCODER_CIRCUMFERENCE;
  encoder_m2speed = (float)count2 / 1456.0f / dt * ENCODER_CIRCUMFERENCE;

  __HAL_TIM_SET_COUNTER(&htim_E1, 0);
  __HAL_TIM_SET_COUNTER(&htim_E2, 0);

  encoder_distance += (encoder_m1speed + encoder_m2speed) / 2.0f * dt;
}
