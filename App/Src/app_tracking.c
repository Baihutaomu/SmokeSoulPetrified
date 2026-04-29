#include "app_tracking.h"

#include "bsp_nchd12.h"
#include "bsp_hwt101.h"
#include "algo_pid.h"
#include "app_motor.h"

#define TRACKING_SENSER_DISTANCE 0.085f

struct PID_t tracking_pid = {
  .kp = 2.0f,
  .ki = 0.0f,
  .kd = 0.0f,
  .output_max = 30.0f,
  .output_min = -30.0f,
};

uint8_t tracking_trustworthy;

void Tracking_Start(void)
{
  // Motor_SetSpeed(0.05f);
  Motor_SetSpeed(0.0f);
}

uint8_t Tracking_IsTrustworthy(void)
{
  return tracking_trustworthy;
}

float Tracking_GetValue(void)
{
  return tracking_pid.actual / 100.0f;
}

float Tracking_GetSenserDistance(void)
{
  return TRACKING_SENSER_DISTANCE;
}

float Tracking_GetOutput(void)
{
  // return output_angle;
  return tracking_pid.output;
}

void Tracking_Tick(void)
{
  static uint32_t counter = 0;

  if(++counter >= 20) {
    counter = 0;

    uint16_t input = NCHD12_GetValue();

    float value = 0.0f;
    uint8_t cnt = 0;
    uint8_t get_line = 0;
    for(uint8_t i = 0; i < 12; ++i) {
      if(input & (0x0001 << i)) {
        if(get_line == 2) { // 检测到两条线，放弃当次结果
          cnt = 0;
          break;
        }
        get_line = 1;
        ++cnt;
        value += (float)i;
      } else {
        if(get_line == 1) {
          get_line = 2;
        }
      }
    }
    // 如果有检测到线，刷新pid
    if(cnt) {
      tracking_trustworthy = 1;
      value /= (float)cnt;
      value -= 5.5f;  // 将线在正中间作为0;
      // 计算pid
      tracking_pid.actual = value;
      PID_Update(&tracking_pid);
      float output_angle = HWT101_GetYaw() - tracking_pid.output;
      if(output_angle > 180.0f) {
        output_angle -= 360.0f;
      }
      if(output_angle < -180.0f) {
        output_angle += 360.0f;
      }
      Motor_SetAngle(output_angle);
    } else {
      tracking_trustworthy = 0;
    }
  }
}
