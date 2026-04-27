#ifndef ALGO_PID_H
#define ALGO_PID_H

#include <stdint.h>

struct PID_t {
  float kp, ki, kd;
  float error, last_error;
  float error_integral;
  float output_max, output_min;
  float target, current, output;
};

void PID_Update(struct PID_t *pid);

#endif
