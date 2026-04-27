#include "algo_filter.h"

float Filter_Mean(float input, float *list, uint32_t size)
{
  float sum = 0.0f;
  for(uint32_t i = size - 1; i > 0; --i) {
    list[i] = list[i - 1];
    sum += list[i];
  }
  list[0] = input;
  sum += list[0];

  return sum / (float)size;
}
