#include "app_tracking.h"

#include "bsp_nchd12.h"
#include "bsp_hwt101.h"
#include "algo_pid.h"
#include "app_motor.h"

#define TRACKING_SENSER_DISTANCE 0.085f

struct PID_t tracking_pid = {
  .kp = 3.0f,
  .ki = 0.0f,
  .kd = 0.0f,
  .output_max = 30.0f,
  .output_min = -30.0f,
};

uint8_t tracking_trustworthy;
uint8_t tracking_findCounter;
uint8_t tracking_findLine;
uint8_t tracking_motorControl;
float tracking_speed;

void Tracking_MotorControlStart(float speed)
{
  tracking_speed = speed;
  tracking_motorControl = 1;
}

void Tracking_MotorControlStop(void)
{
  tracking_motorControl = 0;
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

uint8_t Tracking_FindLine(void)
{
  return tracking_findLine;
}

void Tracking_Tick(void)
{
  static uint32_t counter = 0;

  if(++counter >= 20) {
    counter = 0;

    // 获取灰度传感器测量值
    uint16_t input = NCHD12_GetValue();
    // 将检测到的线位置量化为一个值
    float value = 0.0f;
    uint8_t cnt = 0;
    uint8_t get_line = 0;
    for(uint8_t i = 0; i < 12; ++i) {
      if(input & (0x0001 << i)) {
        if(get_line == 2) { // 检测到两条线，放弃当次结果
          cnt = 255;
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
    if(cnt == 255) {
      tracking_trustworthy = 0;
      return;
    }
    // 如果有检测到线，刷新pid
    if(cnt) {
      tracking_trustworthy = 1;
      // 如果连续五次找到线，置找到线标志
      if(tracking_findCounter-- <= 1) {
        tracking_findCounter = 1;
        tracking_findLine = 1;
      }
      tracking_findCounter = 0;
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
      if(tracking_motorControl) {
        Motor_SetSpeed(tracking_speed);
        Motor_SetAngle(output_angle);
      } else {
        tracking_pid.error_integral = 0.0f;
      }
    } else {
      tracking_trustworthy = 0;
      // 如果连续十次没有找到线，清除找到线标志
      if(tracking_findCounter++ >= 10) {
        tracking_findCounter = 10;
        tracking_findLine = 0;
      }
    }
  }
}
