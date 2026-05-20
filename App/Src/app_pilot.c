#include "app_pilot.h"

#include "app_tracking.h"
#include "app_navigation.h"
#include "app_coordinate.h"
#include "bsp_hwt101.h"
#include <math.h>
#include <string.h>
#include "bsp_console.h"
#include "app_motor.h"

#define PI 3.141592f
#define DtoR 0.01745329f

enum Pilot_Status {
  PILOT_START,
  PILOT_TRACKING,
  PILOT_AUTO,
};

char pilot_curModeName[16];

enum Pilot_Status pilot_state = PILOT_START;

float pilot_speed;
int8_t pilot_n = -1;

void Pilot_Start(float speed, int8_t n)
{
  pilot_speed = speed;
  pilot_n = n;
  // 启动电机
  Motor_SetSpeed(pilot_speed);
  strcpy(pilot_curModeName, "Start   ");
  // 不开启控制台输出
  Coordinate_EnableConsole(0);
}

int8_t Pilot_GetN(void)
{
  return pilot_n;
}

char *Pilot_GetCurModeName(void)
{
  return pilot_curModeName;
}

void Pilot_FittingCircle(const float *xl, const float *yl, uint32_t n,
                         float *cx, float *cy, float *r)
{
  float Sx = 0.0f;
  float Sy = 0.0f;

  for(uint32_t i = 0; i < n; ++i) {
    float x = xl[i];
    float y = yl[i];

    Sx += x;
    Sy += y;
  }

  float _x = Sx / (float)n;
  float _y = Sy / (float)n;

  float Mxx = 0.0f;
  float Myy = 0.0f;
  float Mxy = 0.0f;
  float U = 0.0f;
  float V = 0.0f;

  for(uint32_t i = 0; i < n; ++i) {
    float x_ = xl[i] - _x;
    float y_ = yl[i] - _y;
    float Z_ = x_ * x_ + y_ * y_;

    Mxx += x_ * x_;
    Myy += y_ * y_;
    Mxy += x_ * y_;
    U += x_ * Z_;
    V += y_ * Z_;
  }

  float delta = Mxx * Myy - Mxy * Mxy;
  float A = (-U * Myy + V * Mxy) / delta;
  float B = (-V * Mxx + U * Mxy) / delta;

  float C = -(Mxx + Myy) / (float)n;

  float xc = -A * 0.5f;
  float yc = -B * 0.5f;

  *cx = xc + _x;
  *cy = yc + _y;
  *r = sqrtf(xc * xc + yc * yc - C);
}

void Pilot_Process(void)
{
  switch(pilot_state) {
    case PILOT_START:
      // 在开始状态，如果找到线，切换至巡线模式
      if(pilot_n) {
        if(pilot_n > 0) --pilot_n;
        if(Tracking_FindLine()) {
          // 电机控制权交给循迹模块
          Tracking_MotorControlStart(pilot_speed);
          pilot_state = PILOT_TRACKING;
          strcpy(pilot_curModeName, "Tracking");
        }
      } else {
        Motor_SetSpeed(0.0f);
        strcpy(pilot_curModeName, "Stop    ");
      }
      break;
    case PILOT_TRACKING:
      // 循迹状态下找不到线了，计算路径并切换至自动行驶模式
      if(!Tracking_FindLine()) {
        // 在此计算圆拟合和设置自动状态路径
        // 计算圆拟合
        float *x_list = Coordinate_GetXList();
        float *y_list = Coordinate_GetYList();
        uint32_t n = Coordinate_GetListSize();
        float cx, cy, r;
        Pilot_FittingCircle(x_list, y_list, n, &cx, &cy, &r);
        // 发送至上位机
        Coordinate_EnableConsole(0);
        HAL_Delay(100);
        Console_Printf("circle:%f:%f:%f\r\n", cx, cy, r);
        HAL_Delay(100);
        // 计算目标点，当前黑线的最后一个点与圆心连线延长线与圆的交点
        float lineEnd_x = Coordinate_GetXList()[Coordinate_GetListSize() - 1];
        float lineEnd_y = Coordinate_GetYList()[Coordinate_GetListSize() - 1];
        float cur_theta = atan2f(lineEnd_y - cy, lineEnd_x - cx);
        float R = sqrtf((lineEnd_x - cx) * (lineEnd_x - cx) +
          (lineEnd_y - cy) * (lineEnd_y - cy));
        float tar_x = (2.0f * cx - lineEnd_x) / R * r;
        float tar_y = (2.0f * cy - lineEnd_y) / R * r;
        float tar_alpha = cur_theta - PI * 0.5f;
        // 发送至上位机
        HAL_Delay(100);
        Console_Printf("point:%f:%f\r\n", tar_x, tar_y);
        HAL_Delay(100);
        // 将电机控制器从循迹模块切换到导航模块
        Tracking_MotorControlStop();
        Navigation_MotorControlStart();
        // 设置目标点
        Navigation_SetSpeed(pilot_speed);
        Navigation_SetTarget(tar_x, tar_y, tar_alpha / DtoR, 0.2f);
        pilot_state = PILOT_AUTO;
        strcpy(pilot_curModeName, "Auto    ");
      }
      break;
    case PILOT_AUTO:
      // 自动行驶模式下如果到达设定的目标点，切换到开始模式
      if(Navigation_ReachTarget()) {
        // 收回电机控制权
        Navigation_MotorControlStop();
        Coordinate_ClearList();
        pilot_state = PILOT_START;
        strcpy(pilot_curModeName, "Start   ");
      }
      break;
  }
}

void Pilot_Tick(void)
{

}
