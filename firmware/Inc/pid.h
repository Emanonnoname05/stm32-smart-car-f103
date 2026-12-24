#ifndef PID_H
#define PID_H

#include <stdint.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float err_prev1;
    float err_prev2;
    float output;
    float out_min;
    float out_max;
} IncPID_t;

void IncPID_Init(IncPID_t *pid, float kp, float ki, float kd, float out_min, float out_max);
void IncPID_Reset(IncPID_t *pid);
int8_t IncPID_Update(IncPID_t *pid, float target, float measured);

#endif /* PID_H */
