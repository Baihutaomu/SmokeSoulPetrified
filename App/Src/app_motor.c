#include "app_motor.h"

#include "bsp_pwm.h"
#include "bsp_encoder.h"
#include "bsp_hwt101.h"
#include "algo_filter.h"
#include "algo_pid.h"
#include <math.h>

#include "bsp_console.h"
#include "stdio.h"

#define MOTOR_PID_FREQ 100
#define MOTOR_FILTER_LIST_SIZE 10

struct PID_t motor_pid_m1speed = {
  .kp = 1400.0f,
  .ki = 115.0f,
  .kd = 0.0f,
  .output_max = 500.0f,
  .output_min = -500.0f,
};
struct PID_t motor_pid_m2speed = {
  .kp = 1400.0f,
  .ki = 115.0f,
  .kd = 0.0f,
  .output_max = 500.0f,
  .output_min = -500.0f,
};
struct PID_t motor_pid_angle = {
  .kp = 0.005f,
  .ki = 0.0f,
  .kd = 0.0f,
  .output_max = 0.05f,
  .output_min = -0.05f,
};

float motor_filteredSpeed;

float motor_targetSpeed;

void Motor_Init(void)
{

}

void Motor_SetSpeed(float speed)
{
  motor_targetSpeed = speed;
}

void Motor_SetAngle(float angle)
{
  motor_pid_angle.target = angle;
}

float Motor_GetFilteredSpeed(void)
{
  return motor_filteredSpeed;
}

void Motor_Tick(void)
{
  static uint32_t counter = 0;
  static const uint32_t delta_ms = 1000 / MOTOR_PID_FREQ;
  static const float delta_s = 1.0f / (float)MOTOR_PID_FREQ;

  static float m1filter_list[MOTOR_FILTER_LIST_SIZE];
  static float m2filter_list[MOTOR_FILTER_LIST_SIZE];

  if(++counter >= delta_ms) {
    counter = 0;

    // 以下内容即将作废，之后会在控制台模块建立统一的命令解码分发系统
    // 接收调试命令 ------------------------------------------------
    // if(Console_Received()) {
    //   char *command = (char*)Console_GetReceiveData();
    //   float var;
    //   if(sscanf(command, "skp:%f", &var) == 1) {
    //     motor_pid_speed.kp = var;
    //   }
    //   if(sscanf(command, "ski:%f", &var) == 1) {
    //     motor_pid_speed.ki = var;
    //   }
    //   if(sscanf(command, "skd:%f", &var) == 1) {
    //     motor_pid_speed.kd = var;
    //   }
    //   if(sscanf(command, "star:%f", &var) == 1) {
    //     motor_pid_speed.target = var;
    //   }
    //   if(sscanf(command, "akp:%f", &var) == 1) {
    //     motor_pid_angle.kp = var;
    //   }
    //   if(sscanf(command, "aki:%f", &var) == 1) {
    //     motor_pid_angle.ki = var;
    //   }
    //   if(sscanf(command, "akd:%f", &var) == 1) {
    //     motor_pid_angle.kd = var;
    //   }
    //   if(sscanf(command, "atar:%f", &var) == 1) {
    //     motor_pid_angle.target = var;
    //   }
    // }
    // -----------------------------------------------------------

    // 刷新编码器
    Encoder_Update(delta_s);

    // 角度环pid
    motor_pid_angle.actual = HWT101_GetYaw();
    if(fabsf(motor_pid_angle.actual - motor_pid_angle.target) > 180.0f) {
      if(motor_pid_angle.actual > motor_pid_angle.target) {
        motor_pid_angle.actual -= 360.0f;
      } else {
        motor_pid_angle.actual += 360.0f;
      }
    }
    PID_Update(&motor_pid_angle);

    // 速度环pid
    // 分别计算两个轮子的目标速度
    motor_pid_m1speed.target = motor_targetSpeed - motor_pid_angle.output;
    motor_pid_m2speed.target = motor_targetSpeed + motor_pid_angle.output;
    // 读取两个轮子的当前速度
    motor_pid_m1speed.actual = Filter_Mean(Encoder_GetM1Speed(),
      m1filter_list, MOTOR_FILTER_LIST_SIZE);
    motor_pid_m2speed.actual = Filter_Mean(Encoder_GetM2Speed(),
      m2filter_list, MOTOR_FILTER_LIST_SIZE);
    motor_filteredSpeed = (motor_pid_m1speed.actual + motor_pid_m2speed.actual) / 2.0f;
    // 刷新pid
    PID_Update(&motor_pid_m1speed);
    PID_Update(&motor_pid_m2speed);

    // 如果目标速度在正常范围内（正常在哪了我请问），就正常设定PWM输出
    if(fabsf(motor_targetSpeed) <= 1000.0f) {
      PWM_SetM1((int16_t)motor_pid_m1speed.output);
      PWM_SetM2((int16_t)motor_pid_m2speed.output);
    } else {  // 否则清空pid积分项
      motor_pid_m1speed.error_integral = 0.0f;
      motor_pid_m2speed.error_integral = 0.0f;
      motor_pid_angle.error_integral = 0.0f;
      // 并根据参数设定为刹车或滑动模式
      if(motor_targetSpeed > 0.0f) {
        PWM_SetM1(PWM_COAST);
        PWM_SetM2(PWM_COAST);
      } else {
        PWM_SetM1(0);
        PWM_SetM2(0);
      }
    }
  }

  static uint32_t counter_console = 0;

  if(counter_console >= 10) {
    counter_console = 0;
    // Console_Printf("%f,%f,%f\r\n",
    //   motor_pid_angle.target, motor_pid_angle.actual, motor_pid_angle.output);
  }
}
