#include "app_navigation.h"

#include "app_coordinate.h"
#include "bsp_hwt101.h"
#include <math.h>
#include "algo_pid.h"

#include "app_motor.h"
#include "bsp_console.h"

#define DtoR 0.01745329f

float navigation_speed;

int8_t navigation_staCirDir;
int8_t navigation_tarCirDir;
float navigation_staCirX;
float navigation_staCirY;
float navigation_tarCirX;
float navigation_tarCirY;
float navigation_staAng;
float navigation_staPoiAng;
float navigation_tarAng;
float navigation_tarPoiAng;
float navigation_staPoiX;
float navigation_staPoiY;
float navigation_tarPoiX;
float navigation_tarPoiY;
float navigation_r;
float navigation_distance;
uint8_t navigation_reachTarget;

uint8_t navigation_navigating;

struct PID_t navigation_pid_distance = {
  .kp = 0.0f,
  .ki = 0.0f,
  .kd = 0.0f,
  .output_max = 0.05f,
  .output_min = 0.05f,
};

void Navigation_SetSpeed(float speed)
{
  navigation_speed = speed;
}

void Navigation_SetStepTarget(float x, float y)
{
  // 获取原坐标
  float x_ori, y_ori;
  Coordinate_Get(&x_ori, &y_ori);
  float dx = x - x_ori;
  float dy = y - y_ori;
  float targetAngle = atan2f(dy, dx);
  Motor_SetAngle(targetAngle);
}

void Navigation_SetTarget(float x_tar, float y_tar, float angle_tar, float r)
{
  // 获取原坐标
  float x_ori, y_ori;
  Coordinate_Get(&x_ori, &y_ori);
  float angle_ori = HWT101_GetYaw();

  // 计算运行轨迹
  float sin_ori = sinf(angle_ori * DtoR);
  float cos_ori = cosf(angle_ori * DtoR);
  float r_sin_ori = r * sin_ori;
  float r_cos_ori = r * cos_ori;
  float sin_tar = sinf(angle_tar * DtoR);
  float cos_tar = cosf(angle_tar * DtoR);
  float r_sin_tar = r * sin_tar;
  float r_cos_tar = r * cos_tar;
  // 原位置的两个切圆
  float CA1x = x_ori + r_sin_ori;
  float CA1y = y_ori - r_cos_ori;
  float CA2x = x_ori - r_sin_ori;
  float CA2y = y_ori + r_cos_ori;
  // 目标位置的两个切圆
  float CB1x = x_tar + r_sin_tar;
  float CB1y = y_tar - r_cos_tar;
  float CB2x = x_tar - r_sin_tar;
  float CB2y = y_tar + r_cos_tar;
  // 计算原位置的两个切圆哪个离目标位置近
  float d_CA1 = sqrtf((CA1x - x_tar) * (CA1x - x_tar) +
                      (CA1y - y_tar) * (CA1y - y_tar));
  float d_CA2 = sqrtf((CA2x - x_tar) * (CA2x - x_tar) +
                      (CA2y - y_tar) * (CA2y - y_tar));
  float CAx = 0.0f;
  float CAy = 0.0f;
  uint8_t CA_num = 0;
  if(d_CA1 <= d_CA2) {
    CAx = CA1x;
    CAy = CA1y;
    CA_num = 1;
  } else {
    CAx = CA2x;
    CAy = CA2y;
    CA_num = 2;
  }
  // 计算目标位置的两个切圆哪个离原位置近
  float d_CB1 = sqrtf((CB1x - x_ori) * (CB1x - x_ori) +
                      (CB1y - y_ori) * (CB1y - y_ori));
  float d_CB2 = sqrtf((CB2x - x_ori) * (CB2x - x_ori) +
                      (CB2y - y_ori) * (CB2y - y_ori));
  float CBx = 0.0f;
  float CBy = 0.0f;
  uint8_t CB_num = 0;
  if(d_CB1 <= d_CB2) {
    CBx = CB1x;
    CBy = CB1y;
    CB_num = 1;
  } else {
    CBx = CB2x;
    CBy = CB2y;
    CB_num = 2;
  }
  // 一些向量
  float vx = CBx - CAx;   // 两圆心之间的向量，由原指向目标
  float vy = CBy - CAy;
  float d = sqrtf(vx * vx + vy * vy); // v的模
  float ux = vx / d;  // v方向的单位向量
  float uy = vy / d;
  float nx = -uy;   // 与v垂直的单位向量
  float ny = ux;
  // 如果两圆方向一样，计算外公切线；否则计算内公切线
  if(CA_num == CB_num) {
    // 计算原位置的两个切点
    float PA1x = CAx + nx * r;
    float PA1y = CAy + ny * r;
    float PA2x = CAx - nx * r;
    float PA2y = CAy - ny * r;
    // 选择切点
    float v_ori_x = x_ori - CAx;  // 圆心指向原位置的向量
    float v_ori_y = y_ori - CAy;
    float v_PA1_x = PA1x - CAx;   // 圆心指向切点1的向量
    float v_PA1_y = PA1y - CAy;
    float PAx = 0.0f;
    float PAy = 0.0f;
    float PBx = 0.0f;
    float PBy = 0.0f;
    float voXvp = v_ori_x * v_PA1_y - v_ori_y * v_PA1_x;
    if((voXvp > 0.0f && CA_num == 2) || (voXvp <= 0.0f && CA_num == 1)) {
      PAx = PA1x;
      PAy = PA1y;
      PBx = CBx + nx * r;
      PBy = CBy + ny * r;
    } else {
      PAx = PA2x;
      PAy = PA2y;
      PBx = CBx - nx * r;
      PBy = CBy - ny * r;
    }
    // 计算完了？

  } else {
    // 一些中间变量（sin和cos）
    float s = 2.0f * r / d;
    float c = sqrtf((d - 2.0f * r) * (d + 2.0f * r)) / d;
    // 计算原位置的两个切点
    float PA1x = CAx + r * (s * ux + c * nx);
    float PA1y = CAy + r * (s * uy + c * ny);
    float PA2x = CAx + r * (s * ux - c * nx);
    float PA2y = CAy + r * (s * uy - c * ny);
    // 计算由圆心指向圆周两个点的向量
    float v_ori_x = x_ori - CAx;  // 圆心指向原位置的向量
    float v_ori_y = y_ori - CAy;
    float v_PA1_x = PA1x - CAx;   // 圆心指向切点1的向量
    float v_PA1_y = PA1y - CAy;
    // 最终的切点
    float PAx = 0.0f;
    float PAy = 0.0f;
    float PBx = 0.0f;
    float PBy = 0.0f;
    // 计算选择哪个切点
    float voXvp = v_ori_x * v_PA1_y - v_ori_y * v_PA1_x;
    if((voXvp > 0.0 && CA_num == 2) || (voXvp <= 0.0 && CA_num == 1)) {
      PAx = PA1x;
      PAy = PA1y;
      PBx = CBx - r * (s * ux + c * nx);
      PBy = CBy - r * (s * uy + c * ny);
    } else {
      PAx = PA2x;
      PAy = PA2y;
      PBx = CBx - r * (s * ux - c * nx);
      PBy = CBy - r * (s * uy - c * ny);
    }
    // 计算完了？
  }
  navigation_navigating = 1;
}

uint8_t Navigation_ReachTarget(void)
{
  return navigation_reachTarget;
}

void Navigation_GetDistancePoint(float dis, float *x, float *y)
{
  // 计算第一段圆弧的长度
  float da = navigation_staPoiAng - navigation_staAng;
  if(da > 180.0f) da -= 360.0f;
  if(da < -180.0f) da += 360.0f;
  float l1 = da / DtoR * navigation_r;
  // 计算直线的长度
  float dx = navigation_tarPoiX - navigation_staPoiX;
  float dy = navigation_tarPoiY - navigation_staPoiY;
  float l2 = sqrtf(dx * dx + dy * dy);
  // 计算第二段圆弧的长度
  da = navigation_tarPoiAng - navigation_tarAng;
  if(da > 180.0f) da -= 360.0f;
  if(da < -180.0f) da += 360.0f;
  float l3 = da / DtoR * navigation_r;

  // 分别考虑目标位置在三段线上的情况
  if(dis < l1) {
    if(navigation_staCirDir > 0) {
      float rad = navigation_staAng * DtoR + dis / navigation_r;
      *x = navigation_staCirX + navigation_r * cosf(rad);
      *y = navigation_staCirY + navigation_r * sinf(rad);
    } else {
      float rad = navigation_staAng * DtoR - dis / navigation_r;
      *x = navigation_staCirX + navigation_r * cosf(rad);
      *y = navigation_staCirY + navigation_r * sinf(rad);
    }
  } else if(dis < l1 + l2) {
    float d = dis - l1;
    *x = navigation_staPoiX + dx / l2 * d;
    *y = navigation_staPoiY + dy / l2 * d;
  } else if(dis < l1 + l2 + l3) {
    float d = dis - l1 - l2;
    if(navigation_tarCirDir > 0) {
      float rad = navigation_tarAng * DtoR + d / navigation_r;
      *x = navigation_tarCirX + navigation_r * cosf(rad);
      *y = navigation_tarCirY + navigation_r * sinf(rad);
    } else {
      float rad = navigation_tarAng * DtoR - d / navigation_r;
      *x = navigation_tarCirX + navigation_r * cosf(rad);
      *y = navigation_tarCirY + navigation_r * sinf(rad);
    }
  } else {
    navigation_reachTarget = 1;
  }
}

void Navigation_Tick(void)
{
  static uint32_t counter = 0;
  static const uint32_t delta_ms = 100;
  static const float delta_s = (float)delta_ms / 1000.0f;
  static const float trackingDistance = 0.02f;

  if(++counter >= delta_ms) {
    counter = 0;

    if(navigation_navigating) {
      // 当前步的目标点
      float stepTarX = 0.0f;
      float stepTarY = 0.0f;
      Navigation_GetDistancePoint(
        navigation_distance + trackingDistance, &stepTarX, &stepTarY);
      // 如果当前未抵达目标，继续计算
      if(!navigation_reachTarget) {
        // 将目标点设为当前步的目标
        Navigation_SetStepTarget(stepTarX, stepTarY);
        // 递增已行驶的路程
        navigation_distance += navigation_speed * delta_s;
        // 获取当前位置，并根据与步目标点的距离动态调整速度
        float curX, curY;
        Coordinate_Get(&curX, &curY);
        float disX = stepTarX - curX;
        float disY = stepTarY - curY;
        float curDis = sqrtf(disX * disX + disY * disY);
        navigation_pid_distance.target = trackingDistance;
        navigation_pid_distance.actual = curDis;
        PID_Update(&navigation_pid_distance);
        Motor_SetSpeed(navigation_speed + navigation_pid_distance.output);
      } else {  // 如果已经到达目标，停止导航
        navigation_navigating = 0;
      }
    }
  }
}
