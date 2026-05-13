#include "app_coordinate.h"

#include "app_tracking.h"
#include "bsp_hwt101.h"
#include "bsp_encoder.h"
#include <math.h>
#include "bsp_console.h"
#include "bsp_can.h"

#define LINE_LIST_SIZE 256
#define DtoR 0.01745329f

float Coordinate_x = 0.0f;
float Coordinate_y = 0.0f;

float Coordinate_lineX[LINE_LIST_SIZE];
float Coordinate_lineY[LINE_LIST_SIZE];
uint32_t Coordinate_lineIndex = 0;

uint8_t coordinate_enableConsole;

void Coordinate_Get(float *x, float *y)
{
  *x = Coordinate_x;
  *y = Coordinate_y;
}

float *Coordinate_GetXList(void)
{
  return Coordinate_lineX;
}

float *Coordinate_GetYList(void)
{
  return Coordinate_lineY;
}

uint32_t Coordinate_GetListSize(void)
{
  return Coordinate_lineIndex;
}

void Coordinate_ClearList(void)
{
  Coordinate_lineIndex = 0;
}

void Coordinate_EnableConsole(uint8_t state)
{
  coordinate_enableConsole = state;
}

void Coordinate_Send(void)
{
  uint8_t txData1[8];
  uint8_t txData2[8];

  *(float*)txData1 = Coordinate_x;
  *(float*)(txData1 + 4)= Coordinate_y;

  *(float*)txData2 = HWT101_GetYaw();

  // x轴坐标和y轴坐标
  CAN_TransmitData(0x7FE, CAN_ID_STD, txData1, 8);
  // 偏航角
  CAN_TransmitData(0x7FD, CAN_ID_STD, txData2, 4);
}

void Coordinate_Tick(void)
{
  static uint32_t counter_updatePosition = 0;
  static uint32_t counter_updateLine = 0;
  static float last_angle = 0.0f;

  if(++counter_updatePosition >= 10) {
    counter_updatePosition = 0;

    // 更新小车的位置
    float cur_angle = HWT101_GetYaw();
    if(fabsf(last_angle - cur_angle) > 180.0f) {
      if(last_angle > cur_angle) {
        last_angle -= 360.0f;
      } else {
        last_angle += 360.0f;
      }
    }
    float ave_angle = (cur_angle + last_angle) / 2.0f;
    last_angle = cur_angle;
    float distance = Encoder_GetDistance();
    Encoder_SetDistance(0.0f);
    Coordinate_x += cosf(ave_angle * DtoR) * distance;
    Coordinate_y += sinf(ave_angle * DtoR) * distance;

    // 发送小车的坐标和姿态至云台
    Coordinate_Send();

    if(++counter_updateLine >= 50) {
      counter_updateLine = 0;
      // 如果当前灰度传感器数据可信，添加黑线坐标点
      if(Tracking_IsTrustworthy()) {
        float x = Coordinate_x;
        float y = Coordinate_y;
        float sin_a = sinf(cur_angle * DtoR);
        float cos_a = cosf(cur_angle * DtoR);
        float senserDistance = Tracking_GetSenserDistance();
        float value = Tracking_GetValue();
        x += cos_a * senserDistance;
        y += sin_a * senserDistance;
        x -= sin_a * value;
        y += cos_a * value;
        Coordinate_lineX[Coordinate_lineIndex] = x;
        Coordinate_lineY[Coordinate_lineIndex] = y;
        if(coordinate_enableConsole) {
          Console_Printf("point:%f:%f\r\npos:%f:%f\r\n",
            x, y, Coordinate_x, Coordinate_y);
        }
        if(Coordinate_lineIndex < LINE_LIST_SIZE - 1) {
          ++Coordinate_lineIndex;
        }
      } else {
        if(coordinate_enableConsole) {
          Console_Printf("pos:%f:%f\r\n", Coordinate_x, Coordinate_y);
        }
      }
    }
  }
}
