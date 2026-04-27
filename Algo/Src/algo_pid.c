#include "algo_pid.h"

void PID_Update(struct PID_t *pid)
{
  // 计算误差
  pid->error = pid->target - pid->current;
  // 更新积分
  if(pid->ki != 0.0f) {   // 存在ki时才累计误差积分
    pid->error_integral += pid->error;
    // 积分限幅
    if(pid->error_integral * pid->ki > pid->output_max) {
      pid->error_integral = pid->output_max / pid->ki;
    }
    if(pid->error_integral * pid->ki < pid->output_min) {
      pid->error_integral = pid->output_min / pid->ki;
    }
  } else {  // 否则清空误差积分
    pid->error_integral = 0.0f;
  }
  // 计算输出
  pid->output = pid->kp * pid->error +
                pid->ki * pid->error_integral +
                pid->kd * (pid->error - pid->last_error);
  // 保存当次误差
  pid->last_error = pid->error;
  // 输出限幅
  if(pid->output > pid->output_max) {
    pid->output = pid->output_max;
  }
  if(pid->output < pid->output_min) {
    pid->output = pid->output_min;
  }
}
