#include "app_motor.h"

#include "bsp_pwm.h"
#include "bsp_encoder.h"
#include "bsp_hwt101.h"
#include "algo_filter.h"
#include "algo_pid.h"
#include <math.h>

#include "bsp_console.h"
#include "stdio.h"

/*
 *
 */

#define MOTOR_PID_FREQ 100
#define MOTOR_FILTER_LIST_SIZE 10

struct PID_t motor_pid_speed = {
  .kp = 1400.0f,
  .ki = 115.0f,
  .kd = 0.0f,
  .output_max = 500.0f,
  .output_min = -500.0f,
};
struct PID_t motor_pid_angle = {
  .kp = 12.0f,
  .ki = 0.1f,
  .kd = 30.0f,
  .output_max = 200.0f,
  .output_min = -200.0f,
};

void Motor_Init(void)
{

}

void Motor_SetSpeed(float speed)
{
  motor_pid_speed.target = speed;
}

void Motor_SetAngle(float angle)
{
  motor_pid_angle.target = angle;
}

void Motor_Tick(void)
{
  static uint32_t counter = 0;
  static const uint32_t delta_ms = 1000 / MOTOR_PID_FREQ;
  static const float delta_s = 1.0f / (float)MOTOR_PID_FREQ;

  static float filter_list[MOTOR_FILTER_LIST_SIZE];

  if(++counter >= delta_ms) {
    counter = 0;

    // 接收调试命令 ------------------------------------------------
    if(Console_Received()) {
      char *command = (char*)Console_GetReceiveData();
      float var;
      if(sscanf(command, "skp:%f", &var) == 1) {
        motor_pid_speed.kp = var;
      }
      if(sscanf(command, "ski:%f", &var) == 1) {
        motor_pid_speed.ki = var;
      }
      if(sscanf(command, "skd:%f", &var) == 1) {
        motor_pid_speed.kd = var;
      }
      if(sscanf(command, "star:%f", &var) == 1) {
        motor_pid_speed.target = var;
      }
      if(sscanf(command, "akp:%f", &var) == 1) {
        motor_pid_angle.kp = var;
      }
      if(sscanf(command, "aki:%f", &var) == 1) {
        motor_pid_angle.ki = var;
      }
      if(sscanf(command, "akd:%f", &var) == 1) {
        motor_pid_angle.kd = var;
      }
      if(sscanf(command, "atar:%f", &var) == 1) {
        motor_pid_angle.target = var;
      }
    }
    // -----------------------------------------------------------

    // 刷新编码器
    Encoder_Update(delta_s);

    // 速度环pid
    motor_pid_speed.actual = Filter_Mean(Encoder_GetSpeed(),
      filter_list, MOTOR_FILTER_LIST_SIZE);
    PID_Update(&motor_pid_speed);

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

    if(fabsf(motor_pid_speed.target) <= 1000.0f) {
      PWM_SetM1((int16_t)(motor_pid_speed.output - motor_pid_angle.output));
      PWM_SetM2((int16_t)(motor_pid_speed.output + motor_pid_angle.output));
    } else {
      motor_pid_speed.error_integral = 0.0f;
      if(motor_pid_speed.target > 0.0f) {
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
